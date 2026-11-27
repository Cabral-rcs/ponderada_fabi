from collections import deque

import rclpy
from rclpy.node import Node
from cg_interfaces.srv import MoveCmd

# Posições são (linha, coluna): a linha cresce para baixo e a coluna para a direita.
DIRECOES = {'up': (-1, 0), 'down': (1, 0), 'left': (0, -1), 'right': (0, 1)}
OPOSTO = {'up': 'down', 'down': 'up', 'left': 'right', 'right': 'left'}


def somar(pos, direcao):
    dl, dc = DIRECOES[direcao]
    return pos[0] + dl, pos[1] + dc


def bfs(livres, inicio, fim):
    """Menor caminho de `inicio` até `fim` passando só por células de `livres`.

    O labirinto é um grafo: cada célula livre é um vértice e cada passo para
    cima, baixo, esquerda ou direita é uma aresta de custo 1. Como a BFS visita
    as células em ordem de distância, a primeira vez que chega em `fim` já é
    pelo caminho mais curto. Devolve a lista de direções (ou None).
    """
    veio_de = {inicio: None}
    fila = deque([inicio])
    while fila:
        atual = fila.popleft()
        if atual == fim:
            break
        for direcao in DIRECOES:
            vizinho = somar(atual, direcao)
            if vizinho in livres and vizinho not in veio_de:
                veio_de[vizinho] = (atual, direcao)
                fila.append(vizinho)

    if fim not in veio_de:
        return None
    caminho = []
    while veio_de[fim] is not None:
        fim, direcao = veio_de[fim]
        caminho.append(direcao)
    return caminho[::-1]


def desenhar(mapa):
    """Imprime um mapa {posição: célula} como texto. '?' é célula desconhecida."""
    simbolo = {'b': '#', 'f': ' ', 'r': 'R', 't': 'T'}
    linhas = [p[0] for p in mapa]
    colunas = [p[1] for p in mapa]
    for i in range(min(linhas), max(linhas) + 1):
        print(''.join(simbolo.get(mapa.get((i, j)), '?')
                      for j in range(min(colunas), max(colunas) + 1)))


class Robo(Node):
    """Nó com o que as duas partes têm em comum: mandar o robô andar."""

    def __init__(self, nome):
        super().__init__(nome)
        self.cliente_mover = self.create_client(MoveCmd, '/move_command')
        self.cliente_mover.wait_for_service()

    def chamar(self, cliente, pedido):
        futuro = cliente.call_async(pedido)
        rclpy.spin_until_future_complete(self, futuro)
        return futuro.result()

    def mover(self, direcao):
        pedido = MoveCmd.Request(direction=direcao)
        return self.chamar(self.cliente_mover, pedido).success
