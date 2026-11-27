# Culling Games: navegação e mapeamento do labirinto

Este repositório parte do simulador [culling_games](https://github.com/rmnicola/culling_games), do professor Rodrigo Nicola. O simulador ficou como estava (pacotes `cg`, `cg_interfaces` e `cg_teleop`). A minha solução é o pacote `cg_solver`, com dois nós:

- `navegar` (parte 1): pede o mapa completo ao simulador, calcula a menor rota até o alvo e leva o robô até lá.
- `mapear` (parte 2): não usa o mapa do simulador. Explora o labirinto só com os sensores, monta o próprio mapa e depois usa esse mapa para chegar ao alvo pela menor rota.

Tentei deixar o código o mais curto possível. São três arquivos em `src/cg_solver/cg_solver/`, e o pacote não depende de nada além do ROS 2.

## Como rodar

Precisa de ROS 2 (testei no Kilted, mas Humble e Jazzy usam as mesmas APIs) e do pygame, que o simulador usa para abrir a janela:

```bash
sudo apt install python3-pygame
```

Clone e compile. Troque `jazzy` pela sua distro, se for outra:

```bash
git clone https://github.com/Cabral-rcs/ponderada_fabi.git && cd ponderada_fabi && source /opt/ros/jazzy/setup.bash && colcon build
```

### Parte 1

Terminal 1, simulador:

```bash
cd ponderada_fabi && source install/setup.bash && ros2 run cg maze --map 1.csv
```

Terminal 2, navegação:

```bash
cd ponderada_fabi && source install/setup.bash && ros2 run cg_solver navegar
```

O nó imprime o labirinto, a posição do robô e do alvo e a rota antes de começar a andar. Quando o robô chega, o simulador troca o labirinto por uma imagem. Qualquer mapa serve: `--map 5.csv`, `--generate` para um labirinto novo, ou nada para um aleatório. O gerador do simulador às vezes deixa o alvo cercado de paredes (medi 72 casos em 10 mil labirintos gerados, uns 0,7%). Nesse caso os dois nós avisam que não existe caminho e param.

### Parte 2

Com o simulador ainda aberto, volte o mesmo labirinto para o começo e rode o mapeamento:

```bash
cd ponderada_fabi && source install/setup.bash && ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}" && ros2 run cg_solver mapear
```

O robô vai percorrer o labirinto todo e voltar para a largada. Depois imprime o mapa que montou, salva o mapa em `mapa_descoberto.csv` (na pasta onde o comando rodou) e vai até o alvo. A rota impressa no fim deve ser igual à da parte 1.

### Se os nós não se enxergarem (WSL)

No meu WSL, os nós ficavam parados esperando o simulador, sem mensagem nenhuma, porque a descoberta do ROS 2 pela rede UDP não funcionava. Usar só memória compartilhada resolveu. Rode isto em todos os terminais antes dos comandos acima:

```bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
```

## Parte 1: navegação com o mapa

O serviço `/get_map` devolve a grade "achatada" numa lista de letras (`b` parede, `f` livre, `r` robô, `t` alvo) e o formato `(linhas, colunas)`. O índice `i` da lista vira a célula `(i // colunas, i % colunas)`.

Com a grade em mãos, tratei o labirinto como um grafo. Cada célula que não é parede é um vértice, e duas células vizinhas (cima, baixo, esquerda, direita) estão ligadas por uma aresta de custo 1. Como todas as arestas custam o mesmo, a busca em largura (BFS) já encontra o menor caminho. Ela visita primeiro tudo que está a 1 passo da largada, depois tudo a 2 passos, e assim por diante, então a primeira vez que chega no alvo é pela rota mais curta. Não precisei de Dijkstra nem de A* aqui.

Durante a busca guardo, para cada célula, de onde vim e qual movimento fiz. No fim é só voltar do alvo até a largada por esse registro e inverter a lista. A rota sai como uma sequência de `up`, `down`, `left` e `right`, que o nó manda um por um para o serviço `/move_command`, sempre esperando a resposta antes do próximo.

## Parte 2: mapeamento com sensores

### Pose, referencial e odometria

Aqui o robô não recebe o mapa nem sabe em que célula do labirinto começou. Por isso ele usa um referencial próprio: a largada é a origem `(0, 0)` e os eixos são os mesmos do simulador (linha cresce para baixo, coluna para a direita). A pose é estimada por odometria. Cada vez que o simulador aceita um movimento (`success: true`), somo o deslocamento daquela direção na pose. Movimento recusado não muda nada.

Todo o mapa fica nesse referencial. Por isso, no mapa `1.csv`, o nó `navegar` diz que o alvo está em `(14, 14)` e o `mapear` diz `(13, 13)`. É o mesmo lugar, só que medido a partir da largada, que no referencial do simulador fica em `(1, 1)`.

### Leitura dos sensores

O tópico `/culling_games/robot_sensors` publica o conteúdo das 8 células em volta do robô, diagonais incluídas. Cada sensor tem um deslocamento fixo em relação ao robô (por exemplo, `up_left` é `(-1, -1)`). Somando esse deslocamento à pose, sei em que célula do mapa anotar a leitura. Assim o mapa cresce a cada passo, e algumas células (as diagonais) entram no mapa antes de o robô pisar nelas.

Um detalhe me pegou: o tópico publica a 100 Hz, e logo depois de um movimento ainda pode chegar uma mensagem que descreve a posição antiga. Se eu anotasse essa leitura na pose nova, o mapa ficaria deslocado. Por isso, depois de cada movimento, descarto as duas primeiras mensagens e uso a terceira.

### Exploração com DFS

Para explorar usei busca em profundidade (DFS) com backtracking:

1. Lê os sensores na posição atual.
2. Se há um vizinho livre (`f`) que ainda não visitei, vou para ele e empilho a direção. Se o simulador recusar o passo, marco a célula como parede.
3. Se não há, desempilho a última direção e faço o movimento oposto, voltando para a célula anterior.
4. Quando a pilha esvazia, o robô está de volta à largada e já visitou tudo.

O robô nunca pisa no alvo durante a exploração, porque o jogo acaba no momento em que ele chega lá. O alvo é visto pelos sensores e anotado no mapa, e isso basta.

### Volta ao alvo e comparação

Com o mapa pronto, rodo a mesma função `bfs` da parte 1, agora sobre o mapa descoberto, saindo da pose atual (a largada). Isso funciona porque a DFS visita todas as células que dá para alcançar sem passar pelo alvo. O menor caminho até o alvo só passa por células desse tipo, então ele está inteiro no mapa descoberto e a BFS encontra a mesma rota que encontraria com o mapa do simulador.

## Resultados

Rodei os dois nós em todos os mapas da pasta `src/cg/maps`, sempre na ordem `navegar`, `reset`, `mapear`. Em todos, a rota da parte 2 saiu igual à da parte 1, passo por passo, e o simulador registrou a vitória no fim. A exploração sempre terminou de volta em `(0, 0)`, sem nenhum movimento recusado. Também comparei cada `mapa_descoberto.csv` com o arquivo original, célula por célula, e os 11 são idênticos (com a largada marcada como livre).

| Mapa | Menor rota (parte 1) | Menor rota (parte 2) | Movimentos de exploração |
|---|---|---|---|
| 1.csv | 102 | 102 | 780 |
| 2.csv | 102 | 102 | 780 |
| 3.csv | 192 | 192 | 780 |
| 4.csv | 114 | 114 | 780 |
| 5.csv | 204 | 204 | 780 |
| 6.csv | 110 | 110 | 780 |
| 7.csv | 96 | 96 | 780 |
| 8.csv | 164 | 164 | 780 |
| 9.csv | 190 | 190 | 780 |
| 10.csv | 48 | 48 | 780 |
| test.csv | 25 | 25 | 1.454 |

A conta dos movimentos de exploração é fixa: a DFS entra uma vez em cada célula nova e sai dela uma vez no backtracking, então são 2 × (células visitadas − 1). Os labirintos têm 392 células que não são parede. Tirando o alvo, onde o robô não pisa, sobram 391, e 2 × 390 = 780. O `test.csv` é uma sala aberta com 729 células livres, ou seja, 728 sem o alvo e 2 × 727 = 1.454.

## Código

```
src/cg_solver/cg_solver/
├── comum.py    # direções, BFS, planejamento da rota, desenho do mapa e o nó base
├── navegar.py  # parte 1
└── mapear.py   # parte 2
```

A BFS fica em `comum.py` e é a mesma nas duas partes. Ela recebe só o conjunto de células livres, a largada e o alvo, então não importa se o mapa veio do simulador ou dos sensores.
