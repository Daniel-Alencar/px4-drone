# Protocolo experimental padronizado — reenvio à Revista Principia

Este documento descreve por que os experimentos estão sendo refeitos, como foram desenhados e
como executá-los. Ele também serve de passagem de contexto para a sessão do Claude Code que vai
rodar o lote no computador mais potente (ver a seção 6).

## 1. Contexto

O artigo "Simulação de arquitetura de controle para coordenação de múltiplos drones" foi recusado
pela Revista Principia na triagem editorial (dez. 2026). Os pontos da editora foram:

- literatura recente insuficiente;
- contribuição e originalidade do híbrido VS-APF pouco delimitadas;
- discussão dos resultados sem confronto com estudos semelhantes;
- limitações pouco explicitadas.

Antes disso, o orientador já tinha apontado a falta de repetições e de média ± desvio padrão.

A reanálise dos logs antigos (`multiples/*/<cenário>/`, script `reanalise_dados_antigos.py`)
encontrou problemas que invalidam parte das comparações do artigo:

1. **Missões diferentes.** Destino a 40 m para APF, Consensus-Based e Leader-Follower, 50 m para o
   Behavior-Based e 80 m para o Virtual Structure e o híbrido. Os critérios de chegada também
   diferiam (1,5 m, 2,0 m ou o centro de massa a menos de 3 m). Por isso, comparações de tempo
   entre algoritmos, como "33% mais rápido que o APF", não são válidas.
2. **Cronômetros diferentes.** O do Leader-Follower inclui 60 s de montagem da formação. No
   Virtual Structure e no híbrido, a montagem ocorre fora do cronômetro. Em nenhum caso o tempo
   vai "da decolagem ao pouso", como o artigo afirma.
3. **Uma execução por condição.** O híbrido teve duas execuções (113,3 e 121,5 s no cenário 1;
   118,0 e 121,6 s no cenário 2); o artigo reportou só a segunda.
4. **Custo computacional medido em relógio de parede**, com o Gazebo e 8 instâncias do PX4 na
   mesma máquina. O APF ficou ativo em cerca de 55% das drone-iterações do híbrido, o que
   explicaria no máximo uma redução de ~1,8 vez, e não as 4,7 vezes reportadas.
5. **O vento de 5 m/s sopra para o Norte, a direção da missão** (vento de cauda).
6. **O Behavior-Based tem repulsão a obstáculos** (`W_OBS`), mas nem todos os drones
   atravessaram os obstáculos nos cenários 1 e 2. O artigo dizia que ele não tinha esse mecanismo.
7. **O código atual do Consensus-Based não corresponde aos logs** (numeração da formação diferente).
8. **Métricas novas que os logs permitem calcular.** Separação mínima entre drones: 0,44–0,72 m no
   APF e no Consensus, quase colisão. Erro de formação: o híbrido fica em ~3 m entre os obstáculos
   e em 0,3–0,5 m fora deles. Tempo de travessia da zona de obstáculos: híbrido 72/70 s contra APF
   115/99 s.

## 2. Desenho experimental

### 2.1 Missão única (config.py)
- 8 drones x500, PX4 SITL + Gazebo, altitude de 10 m, laço de controle com espera de 0,2 s e
  comandos `goto_location`, como nos controladores originais.
- **Fases:**
  - decolagem, cada drone em uma altitude própria (ver a seção 7);
  - **montagem da formação em V na origem, fora do cronômetro**, até todos os drones estarem a
    menos de 1,0 m do seu lugar (mínimo de 10 s, máximo de 60 s), seguida da descida de todos a 10 m;
  - **navegação cronometrada** até o bico chegar a N = 50 m;
  - pouso.
- **Chegada:** cada drone a menos de 1,5 m do seu lugar na formação no destino. Exceção: o
  Behavior-Based não tem posições individuais, então a chegada é o centro de massa a menos de 3 m
  do centro do destino, com todos os drones além de N = 33 m.
- **Tempo limite de 360 s:** a execução é registrada como falha (`tempo_limite`).
- **Obstáculos:** 10 cilindros de raio 1,5 m entre N = 20 e 28 m (`obstacles_world.sdf`). Como as
  posições são conhecidas pelos algoritmos que desviam, a lista fica vazia nos cenários livres.

### 2.2 Algoritmos (leis.py)
As leis de controle foram portadas de `multiples/*/controller.py` **com os mesmos ganhos e a mesma
lógica**. Mudou só a missão. Diferenças em relação aos originais:

- **APF:** cada drone vai para o seu lugar na formação no destino (antes, alvos em linha a 40 m).
- **Behavior-Based:** o ponto comum de destino passa a ser o centro da formação no destino.
- **Leader-Follower:** sem a fase interna de 60 s, porque a montagem agora é comum a todos; a
  repulsão inicial, que só existia nessa fase, deixa de ser usada.
- **Virtual Structure e híbrido:** destino a 50 m (antes 80 m). O híbrido mantém o *waypoint* de
  reagrupamento em 40 m e o gatilho de 5 m para o modo APF.

### 2.3 Cenários
| Cen. | Mundo | Obstáculos | Vento |
|---|---|---|---|
| 1 | obstacles_world | sim | — |
| 2 | wind_lateral_obstacles_world | sim | 5 m/s lateral (Leste) |
| 3 | default | não | — |
| 4 | wind_lateral_default | não | 5 m/s lateral (Leste) |
| 5* | wind_obstacles_world | sim | 5 m/s de cauda (Norte, como no artigo) |
| 6* | wind_default | não | 5 m/s de cauda |

\*Opcionais, fora do plano padrão.

Os mundos com vento lateral estão em `experimentos/worlds/`. São cópias dos originais com a direção
trocada de 90° para 0° e `linear_velocity` de `0 5 0` para `5 0 0`.

### 2.4 Repetições e ordem
- 10 repetições por algoritmo × cenário.
- Consensus, Leader-Follower e Virtual Structure, que não desviam de obstáculos, têm só 3
  repetições nos cenários 1 e 2, para documentar a falha.
- Total: **198 execuções, ~11–14 h**.
- A ordem é aleatória (semente 2026), para não confundir o algoritmo com a deriva térmica ou de
  carga da máquina.
- Em cada repetição, as posições de nascimento recebem um ruído uniforme de ±0,25 m.

### 2.5 Métricas (analisar.py)
- **Taxa de sucesso** e **tempo de missão** (só nas execuções com sucesso). Sucesso = missão concluída,
  sem queda (altitude < 5 m durante a navegação) e sem colisão, com obstáculos ou entre drones.
  "Concluiu (%)" traz à parte o critério de chegada, que só vê a posição horizontal.
- **Tempo de travessia:** até todos os drones passarem de N = 33 m. É comparável entre todos os
  algoritmos, porque não depende do critério de chegada.
- **Percurso médio, eficiência de trajeto** (deslocamento líquido ÷ percurso) e velocidade média.
- **Separação mínima entre drones.** Colisão entre drones se for menor que 0,6 m entre centros.
- **Folga mínima até a superfície dos cilindros.** Colisão se for menor que 0,3 m.
- **Erro de forma da formação em V:** média por drone da distância ao lugar ideal, depois de
  alinhar os centroides. É calculado para todos os algoritmos e separado dentro e fora da zona de
  obstáculos.
- **Violações de segurança:** % do tempo, ponderado pela duração de cada iteração, em que a menor
  distância entre pares de drones fica abaixo de 1,0 m (`--d-seguranca`). Segue a definição de
  Alkhamees et al. (2025).
- **Tempo de recuperação da formação:** do instante em que o último drone passa de N = 29,5 m
  (borda do último cilindro) até o erro de formação ficar abaixo de 0,5 m (`--lim-recuperacao`)
  por 2 s seguidos. Segue a definição de Lu, Zhao e Niu (2025).
  - Só é calculado em execuções com obstáculos e **sem colisão** com eles. Quem atravessa os
    cilindros não desfaz a formação, e a métrica não teria sentido.
  - "Recuperou (%)" é a fração dessas execuções em que a formação se recompôs.
- **Híbrido:** fração de drone-iterações no modo APF.
- **Custo computacional:**
  - durante a simulação: tempo de parede e tempo de CPU da thread, por iteração, cronometrando
    `lei.passo()` inteiro para todos os algoritmos;
  - **offline** (`analisar.py --bench N`): as leis são reexecutadas N vezes sobre as posições
    registradas, fora do simulador. É esse valor que deve ir para o artigo.
- **Agregação:** média ± desvio padrão entre repetições, por algoritmo × cenário.

### 2.6 Arquivos gerados por execução
`resultados/<algoritmo>/cen<k>/rep<NN>/`:

| Arquivo | Conteúdo |
|---|---|
| `log.csv` | posição, velocidade, alvo, modo e chegada de cada drone em cada iteração |
| `iteracoes.csv` | custo de cada iteração |
| `resumo.json` | resultado da execução |
| `lote.json` | dados do lote (poses de nascimento, duração, tentativa) |
| `missao.out` | saída do console |

Os `px4_*.log` só são mantidos em caso de erro de infraestrutura.

## 3. Pré-requisitos no computador de execução
1. PX4-Autopilot compilado em `~/PX4-Autopilot` (`make px4_sitl` já executado uma vez) e
   Gazebo (gz) funcionando, isto é, o `multiples/APF/start.sh` original funciona lá.
2. Python com `mavsdk`, `numpy`, `pandas` e `psutil` (os mesmos usados pelos controladores).
3. **Verificar se o vento age sobre o x500:**
   `grep -rn enable_wind ~/PX4-Autopilot/Tools/simulation/gz/models/x500*/model.sdf`.
   O plugin WindEffects só atua em links com `<enable_wind>true</enable_wind>`. Se não houver,
   **o vento não teve efeito nos experimentos antigos** e é preciso habilitá-lo no modelo (ou numa
   cópia dele) antes do lote. Confirmar no teste do passo 4.3.
4. Espaço em disco: ~100 MB para os resultados. Os `.ulg` do PX4 podem crescer bastante; use
   `--apagar-ulogs` se faltar espaço.

## 4. Execução
```bash
cd px4-drone/experimentos
python3 lote.py --listar                 # 4.1 conferir o plano (198 execuções)
python3 lote.py --simulado --saida /tmp/teste_pipeline --reps 1   # 4.2 pipeline sem PX4 (segundos)
python3 lote.py --teste                  # 4.3 1 execução de cada algoritmo nos cen. 1 e 3 (~1 h)
python3 analisar.py --resultados resultados_teste
nohup python3 lote.py > lote.out 2>&1 &  # 4.4 lote completo em segundo plano (~11–14 h)
tail -f lote.out ; cat resultados/progresso.csv
python3 analisar.py --bench 30           # 4.5 análise final
```
O lote é **retomável**: se for interrompido, rodar de novo continua de onde parou. Execuções com
erro de infraestrutura (o drone não conectou, a telemetria caiu) são repetidas até 2 vezes.
Opções úteis:

| Opção | Efeito |
|---|---|
| `--gui` | abre o Gazebo com interface, para inspecionar visualmente |
| `--px4-dir` | caminho do PX4 |
| `--reps` | número de repetições |
| `--cens 1 2 3 4 5 6` | inclui as variantes com vento de cauda |

## 5. Uso no artigo
| Ponto da editora ou do orientador | O que os novos dados permitem |
|---|---|
| Repetições, média ± desvio padrão | 10 repetições por condição |
| Comparação justa do híbrido | mesma missão; tempo de missão e de travessia; custo offline |
| Compromissos eficiência × formação × segurança | erro de formação, separação mínima, folga, eficiência de trajeto |
| Robustez ao vento | vento lateral (cen. 2 e 4) contra a ausência de vento (cen. 1 e 3) |
| Limitações | continuam: 8 drones, obstáculos estáticos e conhecidos, só simulação |

A revisão de literatura recente (últimos 5 anos) e a delimitação da originalidade são trabalho de
texto, à parte destes experimentos.

## 6. Instruções para a sessão do Claude Code no computador de execução
- Leia este arquivo inteiro antes de executar qualquer coisa.
- Siga a seção 4 **em ordem**. Não pule o teste 4.3. Depois dele, confira com o usuário:
  - as 12 execuções terminaram sem erro de infraestrutura?
  - o APF e o híbrido têm sucesso no cenário 1?
  - Consensus, Leader-Follower e Virtual Structure aparecem com colisão nos obstáculos?
  - o vento lateral desloca os drones para o Leste? Para checar, compare `vel_e` no cen. 4 com o
    cen. 3 no `log.csv`, ou rode `--teste --cens 4`.
- **Não altere ganhos nem a lógica das leis de controle** sem a concordância do usuário. Se algo
  impedir o funcionamento (API do MAVSDK, nome dos mundos, portas), corrija a infraestrutura e
  registre a mudança aqui.
- Não apague nada em `multiples/` (dados originais).
- O lote completo leva ~11–14 h: rode-o em segundo plano (`nohup`) e acompanhe pelo
  `progresso.csv`.
- Ao final, rode `analisar.py --bench 30` e entregue ao usuário a tabela
  `resultados/analise/resumo_por_condicao.md`.

## 7. Registro do ambiente e das mudanças de infraestrutura (27/12/2026)
Nenhum ganho nem lei de controle foi alterado.

- **PX4:** v1.17.0, compilado em `~/PX4-Autopilot`. A versão dos experimentos antigos não está
  registrada no repositório; esta é a versão estável mais próxima dos dados de abril e maio de 2026.
  Os submódulos do NuttX não foram baixados, porque só servem para placas físicas.
- **Gazebo:** Harmonic (gz-sim 8), o do ROS 2 Jazzy.
- **Python:** ambiente virtual em `~/.venvs/px4-drone`, com `mavsdk<4` (3.17.4). A versão 4 mudou a
  API e não funciona com `missao.py`.
- **Antes de rodar `lote.py`**, em cada terminal:
  ```bash
  source /opt/ros/jazzy/setup.bash
  export GZ_DISTRO=harmonic PATH=$HOME/.venvs/px4-drone/bin:$PATH
  ```
- **Vento (corrige o passo 3.3):** o x500 não tem `enable_wind`, mas **o vento age sobre ele mesmo
  assim**, pelo arrasto dos rotores no plugin MulticopterMotorModel. Medido em voo pairado, 2 drones
  por condição:

  | Modelo | Sem vento (`default`) | Vento lateral (`wind_lateral_default`) |
  |---|---|---|
  | x500 original | inclinação de 0,0° | 7,0–7,1° contra o vento; mantém a posição (dp de 0,07 m) |
  | x500 com `enable_wind` no `base_link` | inclinação de 0,0° | não decola e é arrastado para o Leste |

  Por isso, usa-se o **x500 original, sem `enable_wind`**. Nesta versão do PX4 e do Gazebo, a falta
  de `enable_wind` não significa que o vento não teve efeito.
- **`--teste` ignora `--cens`:** o código força os cenários 1 e 3. Para testar os cenários com vento,
  use `--reps 1 --cens 2 4 --saida <outra pasta>`, sem `--teste`.
- **Disco:** os `.ulg` chegam a ~0,9 GB por execução que vai até o tempo limite. O lote completo
  poderia passar de 80 GB, por isso foi rodado com `--apagar-ulogs`.
- **Montagem da formação em altitudes separadas** (`missao.py`, `config.py`; aprovado pelo usuário):
  - **Motivo:** todos os drones iam para a formação a 10 m de altitude, e a rota do drone 5 cruza as
    dos drones 0 e 1. No primeiro teste (APF, cen. 1), o drone 5 capotou nesse trecho, antes do
    cronômetro, e a execução contou como falha do algoritmo. O `montagem_ok` só conferia a posição
    horizontal e não percebeu a queda.
  - **Agora:** cada drone decola para uma altitude própria (10 m + 1,5 m × índice), vai para o seu
    lugar e só então desce a 10 m. Tudo fora do cronômetro. O `resumo.json` ganhou `nivelamento_s`.
  - Queda, formação não montada em 60 s ou não nivelada em 40 s, antes da navegação, viram erro de
    infraestrutura, e o lote repete a execução. Antes, a missão seguia mesmo com a formação incompleta.
  - Os resultados parciais do primeiro teste estão em `testes_preliminares/resultados_teste_antes_correcao/` e **não devem
    ser usados** nas análises.
- **Critério de sucesso** (`analisar.py`; aprovado pelo usuário): no teste, Virtual Structure e
  Consensus-Based "concluíram" o cenário 1 com 7 e 5 drones caídos. Agora queda ou colisão tira o
  sucesso da execução (ver 2.5). O campo `sucesso` do `resumo.json` e do `progresso.csv` continua
  significando só "concluiu"; **para o artigo, use o `analisar.py`**.
- **Telemetria perdida depois de um acidente** (`missao.py`; aprovado pelo usuário): se a telemetria
  falhar depois de uma queda ou de uma colisão com obstáculo, a execução é registrada como
  `falha_navegacao`, com o log salvo, e não é repetida. Antes, o lote repetia a execução até ela
  terminar, o que favorecia os algoritmos que colidem. Sem acidente, continua sendo erro de
  infraestrutura.
- **Teste 4.3 refeito em 27/12/2026:** APF e híbrido têm sucesso nos cenários 1 a 4. Consensus,
  Leader-Follower e Virtual Structure colidem no cenário 1. O Behavior-Based não conclui o cenário 1,
  com dois drones presos entre os cilindros.
- **Lote completo iniciado em 27/12/2026 às 12:29**, com `python lote.py --apagar-ulogs`, sob
  `systemd-inhibit` para o computador não suspender. Para retomar após uma interrupção, use o mesmo
  comando (ver o ambiente no início desta seção).
- **Lote completo concluído em 28/12/2026 às 02:03:** 198 de 198 execuções. Duas tentativas de
  Behavior-Based cen. 2 rep. 08 não geraram resultado e foram repetidas; a terceira valeu. Uma
  execução (Leader-Follower cen. 2 rep. 02) terminou como `falha_navegacao`. Tabela em
  `resultados/analise/resumo_por_condicao.md`, custo offline em `resultados/analise/custo_offline.csv`.
