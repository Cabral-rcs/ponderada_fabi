# Ponderada: navegação e mapeamento no Culling Games

Solução para o labirinto do simulador [culling_games](https://github.com/rmnicola/culling_games), do professor Rodrigo Nicola. Não mexi no simulador (pacotes `cg`, `cg_interfaces` e `cg_teleop`). Todo o meu código está no pacote `cg_solver`, que tem dois nós:

- `navegar` (parte 1): usa o mapa completo do simulador e vai até o alvo pela menor rota.
- `mapear` (parte 2): monta o próprio mapa só com os sensores e depois vai até o alvo usando esse mapa.

## Como rodar

Precisa de ROS 2 e do pygame (`sudo apt install python3-pygame`). Testei no Kilted. Se a sua distro for outra, troque `jazzy` nos comandos.

```bash
git clone https://github.com/Cabral-rcs/ponderada_fabi.git && cd ponderada_fabi && source /opt/ros/jazzy/setup.bash && colcon build
```

Terminal 1, simulador (também aceita `--map 5.csv`, `--generate` ou nenhum argumento para um mapa aleatório):

```bash
cd ponderada_fabi && source install/setup.bash && ros2 run cg maze --map 1.csv
```

Terminal 2, parte 1:

```bash
cd ponderada_fabi && source install/setup.bash && ros2 run cg_solver navegar
```

Terminal 2, parte 2 (volta o labirinto para o começo e explora):

```bash
cd ponderada_fabi && source install/setup.bash && ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}" && ros2 run cg_solver mapear
```

O `mapear` salva o mapa que montou em `mapa_descoberto.csv`, na pasta onde o comando rodou. A rota que ele imprime no fim deve ser igual à da parte 1.

No WSL, se os nós ficarem parados esperando o simulador, rode `export FASTDDS_BUILTIN_TRANSPORTS=SHM` em todos os terminais antes dos comandos (explico isso no devlog).

## Devlog

### 1. Lendo o simulador

Antes de escrever qualquer coisa, li o código do `cg` para saber o que o robô oferece:

- `/get_map` devolve a grade inteira numa lista "achatada" e o formato `(linhas, colunas)`. As células são `b` (parede), `f` (livre), `r` (robô) e `t` (alvo).
- `/move_command` recebe `up`, `down`, `left` ou `right` e responde se o movimento foi aceito.
- `/culling_games/robot_sensors` publica, a 100 Hz, o que há nas 8 células em volta do robô, diagonais incluídas.
- `/reset` recarrega o labirinto.

Quando o robô pisa no alvo, o jogo acaba e o simulador passa a recusar qualquer movimento. Isso pesou na parte 2.

Decidi deixar o simulador intacto e colocar tudo num pacote separado, `cg_solver`, com o código mais curto que eu conseguisse.

### 2. Parte 1: BFS sobre o mapa do simulador

O `navegar` chama `/get_map` e transforma a lista num dicionário `{(linha, coluna): célula}`. O índice `i` vira `(i // colunas, i % colunas)`.

Para achar a rota, tratei cada célula livre como vértice de um grafo, ligada às vizinhas de cima, baixo, esquerda e direita. Usei BFS. Todo passo custa 1, e com custo igual a BFS já devolve o menor caminho, então A* ou Dijkstra não acrescentariam nada. Durante a busca guardo de onde cheguei em cada célula e, no fim, refaço o caminho de trás para frente a partir do alvo.

A rota vira uma lista de direções, que o nó manda uma por vez para `/move_command`, sempre esperando a resposta antes da próxima. No `1.csv` deu 102 passos.

### 3. Parte 2: mapa próprio com os sensores

O `mapear` não chama `/get_map`. O robô não sabe em que célula do labirinto começou, então criei um referencial próprio: a largada é `(0, 0)` e os eixos são os mesmos do simulador (linha para baixo, coluna para a direita). A pose é calculada por odometria. Cada movimento aceito soma o deslocamento daquela direção, e um movimento recusado não muda nada.

Cada sensor tem um deslocamento fixo em relação ao robô (`up_left` é `(-1, -1)`, por exemplo). Somo esse deslocamento à pose e anoto a leitura na célula certa do mapa.

Para explorar, usei DFS com uma pilha. O robô entra na primeira vizinha livre que ainda não visitou e empilha a direção. Quando não tem mais para onde ir, desempilha e faz o movimento oposto (backtracking). Quando a pilha esvazia, ele está de volta na largada e já passou por tudo. O robô não entra no alvo durante a exploração, porque isso encerraria o jogo. Basta os sensores verem o alvo para ele entrar no mapa.

No fim, rodo a mesma `bfs` da parte 1 sobre o mapa descoberto, saindo da largada. A DFS passa por todas as células que dá para alcançar sem pisar no alvo, e o menor caminho até o alvo só usa células desse tipo. Por isso a rota sai igual à da parte 1.

O referencial aparece na saída: no `1.csv`, o `navegar` diz que o alvo está em `(14, 14)` e o `mapear` diz `(13, 13)`. É a mesma célula, medida a partir da largada, que no simulador fica em `(1, 1)`.

### 4. Problemas no caminho

Leitura atrasada dos sensores. Como o tópico publica a 100 Hz, logo depois de um movimento ainda pode chegar uma mensagem de antes dele. Anotada na pose nova, ela deslocaria o mapa uma célula. Para evitar isso, depois de cada movimento descarto as duas primeiras mensagens e uso a terceira.

Reset que ainda não tinha sido aplicado. Num dos primeiros testes rodei o `mapear` logo depois do `/reset`, e a exploração terminou longe da largada. O simulador só aplica o reset no próximo quadro da janela. O `mapear` começou com o jogo ainda no estado de vitória, e os primeiros movimentos foram recusados. Esperando o robô voltar para a largada antes de rodar, o problema sumiu.

Movimento recusado na exploração. Revisando o código, vi que, se um passo fosse recusado, a direção ia para a pilha mesmo assim, e no backtracking a odometria sairia do lugar. Agora um passo recusado marca a célula como parede, que é exatamente o que o simulador está dizendo.

Alvo cercado no `--generate`. O gerador de labirintos do simulador coloca o alvo no centro, numa célula que às vezes fica cercada de paredes. Rodei o gerador 10 mil vezes e isso aconteceu em 72 (0,7%). Antes o nó quebrava com erro. Agora os dois nós avisam que não há caminho e param. Também tratei o caso de rodar o `navegar` de novo sem `/reset`: o alvo some do mapa e o nó pede o reset.

ROS no WSL. No meu WSL os nós não se enxergavam: o `navegar` ficava parado esperando o `/move_command`. Um teste simples de publicar e assinar um tópico recebeu zero mensagens. A descoberta do Fast DDS pela rede UDP não funcionava ali. Com `FASTDDS_BUILTIN_TRANSPORTS=SHM`, que usa só memória compartilhada, as mensagens chegaram todas.

### 5. Testes

Rodei `navegar`, `/reset` e `mapear` em todos os mapas da pasta `src/cg/maps`. Em todos, a rota da parte 2 saiu idêntica à da parte 1 e a exploração terminou na largada, sem nenhum movimento recusado. Também comparei cada `mapa_descoberto.csv` com o arquivo original, célula por célula, e todos bateram.

| Mapa | Parte 1 (passos) | Parte 2 (passos) | Movimentos de exploração |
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

A exploração sempre gasta 2 × (células visitadas − 1) movimentos, uma ida e uma volta por célula. Os labirintos têm 391 células livres sem contar o alvo, o que dá 780. O `test.csv` é uma sala aberta com 728, o que dá 1.454.

Para o teste final clonei este repositório do GitHub, compilei do zero e rodei o simulador e os nós em terminais separados, como descrito acima. Usei o `1.csv`, o `test.csv` e três labirintos do `--generate`, e as rotas das duas partes bateram em todos. Depois que o robô chega, qualquer movimento extra é recusado com `Game has already been won`, o que confirma que ele está no alvo.

## Código

```
src/cg_solver/cg_solver/
├── comum.py    # direções, BFS, planejamento da rota, desenho do mapa e o nó base
├── navegar.py  # parte 1
└── mapear.py   # parte 2
```

A BFS está em `comum.py` e é a mesma nas duas partes. Ela recebe só as células livres, a largada e o alvo, sem saber se o mapa veio do simulador ou dos sensores.
