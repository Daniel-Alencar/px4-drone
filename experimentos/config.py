"""Parâmetros comuns do protocolo experimental padronizado (ver PROTOCOLO.md)."""
import numpy as np

NUM_DRONES = 8
ALTITUDE = 10.0          # m
PERIODO_LACO = 0.2       # s de espera ao fim de cada iteração (igual aos controladores originais)

# Formação em V (N, E) relativa ao bico — mesma geometria dos controladores originais
OFFSETS_V = np.array([
    [0.0, 0.0],       # 0: bico
    [-3.0, 3.0],      # 1
    [-3.0, -3.0],     # 2
    [-6.0, 6.0],      # 3
    [-6.0, -6.0],     # 4
    [-9.0, 9.0],      # 5
    [-9.0, -9.0],     # 6
    [-12.0, -12.0],   # 7
])

# Missão única para todos os algoritmos
ORIGEM = np.array([0.0, 0.0])          # posição do bico na montagem da formação (fora do cronômetro)
DESTINO = np.array([50.0, 0.0])        # posição do bico no destino
ALVOS_INICIAIS = ORIGEM + OFFSETS_V    # (8, 2)
ALVOS_FINAIS = DESTINO + OFFSETS_V     # (8, 2)
CENTRO_FINAL = ALVOS_FINAIS.mean(axis=0)
TOLERANCIA_CHEGADA = 1.5               # m, por drone (critério único)
TOLERANCIA_CENTRO_BB = 3.0             # m, Behavior-Based (sem posições-alvo individuais)
TEMPO_LIMITE_MISSAO = 360.0            # s; acima disso a execução é registrada como falha

# Montagem da formação (fora do cronômetro)
MONTAGEM_TOL = 1.0      # m, erro máximo de cada drone para considerar a formação montada
MONTAGEM_MIN = 10.0     # s
MONTAGEM_MAX = 60.0     # s
# As rotas da grade de nascimento até o V se cruzam: cada drone vai em uma altitude própria e só
# depois, já no seu lugar, desce para ALTITUDE.
ALTITUDES_MONTAGEM = ALTITUDE + 1.5 * np.arange(NUM_DRONES)   # m
MONTAGEM_TOL_ALT = 0.5  # m, erro máximo de altitude depois do nivelamento
NIVELAMENTO_MAX = 40.0  # s
ALTITUDE_QUEDA = 5.0    # m; abaixo disso, antes da navegação, o drone é dado como caído

# Obstáculos: cilindros de raio 1,5 m (mesmas posições do obstacles_world.sdf)
RAIO_CILINDRO = 1.5
OBSTACULOS = np.array([
    [20.0, 0.0], [20.0, 7.0], [20.0, -7.0],
    [24.0, 3.5], [24.0, -3.5], [24.0, 10.5], [24.0, -10.5],
    [28.0, 0.0], [28.0, 7.0], [28.0, -7.0],
])
N_SAIDA_OBSTACULOS = 33.0   # m: além desta coordenada Norte o drone saiu da zona de obstáculos

# Cenários: mundo do Gazebo e se os obstáculos existem
#   1 e 2 = obstáculos (sem / com vento); 3 e 4 = livre (sem / com vento)
#   vento padrão do protocolo: LATERAL (Leste), 5 m/s; 5 e 6 = variantes com vento de cauda (opcionais)
CENARIOS = {
    1: dict(mundo='obstacles_world', obstaculos=True, vento='nenhum'),
    2: dict(mundo='wind_lateral_obstacles_world', obstaculos=True, vento='lateral'),
    3: dict(mundo='default', obstaculos=False, vento='nenhum'),
    4: dict(mundo='wind_lateral_default', obstaculos=False, vento='lateral'),
    5: dict(mundo='wind_obstacles_world', obstaculos=True, vento='cauda'),
    6: dict(mundo='wind_default', obstaculos=False, vento='cauda'),
}

ALGORITMOS = ['APF', 'Behavior-Based', 'Consensus-Based', 'Leader-Follower', 'Virtual-Structure', 'Hybrid-VS-APF']


def obstaculos_do_cenario(cen):
    return OBSTACULOS.copy() if CENARIOS[cen]['obstaculos'] else np.zeros((0, 2))
