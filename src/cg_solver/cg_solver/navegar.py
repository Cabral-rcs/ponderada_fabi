"""Parte 1: pede o mapa inteiro ao simulador, calcula a menor rota e anda até o alvo."""
import rclpy
from cg_interfaces.srv import GetMap

from .comum import Robo, desenhar, planejar


def main():
    rclpy.init()
    robo = Robo('navegar')
    cliente_mapa = robo.create_client(GetMap, '/get_map')
    cliente_mapa.wait_for_service()

    # O serviço manda a grade "achatada" numa lista; o índice vira (linha, coluna).
    resposta = robo.chamar(cliente_mapa, GetMap.Request())
    colunas = resposta.occupancy_grid_shape[1]
    mapa = {(i // colunas, i % colunas): celula
            for i, celula in enumerate(resposta.occupancy_grid_flattened)}
    desenhar(mapa)

    inicio = next(p for p, c in mapa.items() if c == 'r')
    rota = planejar(mapa, inicio)
    if rota is not None:
        robo.seguir(rota)

    robo.destroy_node()
    rclpy.shutdown()
