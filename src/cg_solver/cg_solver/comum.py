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

    O labirinto vira um grafo: cada célula livre é um vértice e cada passo para
    cima, baixo, esquerda ou direita é uma aresta de custo 1. A BFS visita as células em ordem de
    distância, então a primeira vez que chega em `fim` é pelo caminho mais
    curto. Devolve a lista de direções, ou None se não houver caminho.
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


def planejar(mapa, inicio):
    """Procura o alvo no mapa e calcula a menor rota até ele."""
    alvo = next((p for p, c in mapa.items() if c == 't'), None)
    if alvo is None:
        print('Não achei o alvo no mapa. Se o jogo já foi ganho, rode o /reset.')
        return None
    rota = bfs({p for p, c in mapa.items() if c != 'b'}, inicio, alvo)
    if rota is None:
        print(f'O alvo em {alvo} está cercado de paredes, não existe caminho.')
        return None
    print(f'Robô em {inicio}, alvo em {alvo}')
    print(f'Menor rota ({len(rota)} passos): {" ".join(rota)}')
    return rota


def em_grade(mapa):
    """Converte {posição: célula} em lista de linhas. '?' é célula desconhecida."""
    linhas = [p[0] for p in mapa]
    colunas = [p[1] for p in mapa]
    return [[mapa.get((i, j), '?') for j in range(min(colunas), max(colunas) + 1)]
            for i in range(min(linhas), max(linhas) + 1)]


def desenhar(mapa):
    simbolo = {'b': '#', 'f': ' ', 'r': 'R', 't': 'T'}
    for linha in em_grade(mapa):
        print(''.join(simbolo.get(c, '?') for c in linha))


class Robo(Node):
    """Base das duas partes: anda pelo serviço /move_command."""

    def __init__(self, nome):
        super().__init__(nome)
        self.cliente_mover = self.create_client(MoveCmd, '/move_command')
        self.cliente_mover.wait_for_service()

    def chamar(self, cliente, pedido):
        futuro = cliente.call_async(pedido)
        rclpy.spin_until_future_complete(self, futuro)
        return futuro.result()

    def andar(self, direcao):
        """Pede um passo ao simulador. Devolve False se ele recusar."""
        pedido = MoveCmd.Request(direction=direcao)
        return self.chamar(self.cliente_mover, pedido).success

    def seguir(self, rota):
        for direcao in rota:
            if not self.andar(direcao):
                print(f'O simulador recusou o movimento {direcao}.')
                return False
        print('Chegou no alvo!')
        return True
