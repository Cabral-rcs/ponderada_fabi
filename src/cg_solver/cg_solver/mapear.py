"""Parte 2: explora o labirinto só com os sensores, monta o próprio mapa e usa
esse mapa para ir até o alvo pela menor rota.

O robô não sabe onde está no labirinto. Ele adota a própria largada como
origem (0, 0) e acompanha a pose por odometria: a cada movimento aceito pelo
simulador, soma o deslocamento daquela direção. Todo o mapa fica nesse
referencial do robô.
"""
import csv

import rclpy
from rclpy.qos import qos_profile_sensor_data
from cg_interfaces.msg import RobotSensors

from .comum import DIRECOES, OPOSTO, Robo, bfs, desenhar, somar

# Onde fica cada sensor em relação ao robô, em (linha, coluna).
SENSORES = {
    'up': (-1, 0), 'down': (1, 0), 'left': (0, -1), 'right': (0, 1),
    'up_left': (-1, -1), 'up_right': (-1, 1),
    'down_left': (1, -1), 'down_right': (1, 1),
}


class Mapeador(Robo):
    def __init__(self):
        super().__init__('mapear')
        self.leitura = None
        self.create_subscription(RobotSensors, '/culling_games/robot_sensors',
                                 self.ao_receber, qos_profile_sensor_data)
        self.pose = (0, 0)
        self.mapa = {self.pose: 'f'}
        self.passos = 0

    def ao_receber(self, msg):
        self.leitura = msg

    def sentir(self):
        """Lê os 8 sensores e anota o que viu no mapa."""
        # Joga fora as primeiras mensagens: podem ter sido publicadas antes do
        # último movimento e descreveriam a posição antiga.
        for _ in range(3):
            self.leitura = None
            while self.leitura is None:
                rclpy.spin_once(self, timeout_sec=0.1)
        for sensor, (dl, dc) in SENSORES.items():
            celula = (self.pose[0] + dl, self.pose[1] + dc)
            self.mapa[celula] = getattr(self.leitura, sensor)

    def andar(self, direcao):
        if self.mover(direcao):
            self.pose = somar(self.pose, direcao)  # odometria
            self.passos += 1

    def explorar(self):
        """DFS: entra em cada célula livre ainda não visitada e, quando não há
        mais para onde ir, volta pelo caminho que veio (backtracking)."""
        visitados = {self.pose}
        pilha = []
        self.sentir()
        while True:
            # Só entra em 'f'. Pisar no alvo ('t') acabaria o jogo antes da hora.
            livres = [d for d in DIRECOES
                      if self.mapa.get(somar(self.pose, d)) == 'f'
                      and somar(self.pose, d) not in visitados]
            if livres:
                self.andar(livres[0])
                visitados.add(self.pose)
                pilha.append(livres[0])
                self.sentir()
            elif pilha:
                self.andar(OPOSTO[pilha.pop()])
            else:
                return  # pilha vazia: explorou tudo e está de volta na largada


def salvar_csv(mapa, arquivo):
    linhas = [p[0] for p in mapa]
    colunas = [p[1] for p in mapa]
    with open(arquivo, 'w', newline='') as f:
        csv.writer(f).writerows(
            [[mapa.get((i, j), '?') for j in range(min(colunas), max(colunas) + 1)]
             for i in range(min(linhas), max(linhas) + 1)])


def main():
    rclpy.init()
    robo = Mapeador()

    print('Explorando...')
    robo.explorar()
    print(f'Exploração terminou: {robo.passos} movimentos, '
          f'{len(robo.mapa)} células conhecidas')
    desenhar(robo.mapa)
    salvar_csv(robo.mapa, 'mapa_descoberto.csv')
    print('Mapa salvo em mapa_descoberto.csv')

    alvo = next(p for p, c in robo.mapa.items() if c == 't')
    livres = {p for p, c in robo.mapa.items() if c != 'b'}
    rota = bfs(livres, robo.pose, alvo)
    print(f'Robô em {robo.pose}, alvo em {alvo} (referencial do robô)')
    print(f'Menor rota ({len(rota)} passos): {" ".join(rota)}')

    for direcao in rota:
        robo.andar(direcao)
    print('Chegou no alvo!')

    robo.destroy_node()
    rclpy.shutdown()
