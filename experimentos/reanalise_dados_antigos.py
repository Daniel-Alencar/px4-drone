"""Reanálise dos logs ANTIGOS (multiples/*/<cenário>/resultados.csv), usada para diagnosticar o artigo.

Uso: python3 reanalise_dados_antigos.py ../multiples saida.csv
"""
import sys, os
import numpy as np, pandas as pd

BASE = sys.argv[1]
V = np.array([[0, 0], [-3, 3], [-3, -3], [-6, 6], [-6, -6], [-9, 9], [-9, -9], [-12, -12]], float)
V_CB = np.array([[-9, 9], [-6, 6], [-3, 3], [0, 0], [-12, -12], [-9, -9], [-6, -6], [-3, -3]], float)
OFFS = {'Consensus-Based': V, 'Leader-Follower': V, 'Virtual-Structure': V, 'Hybrid-VS-APF': V}
OBS = np.array([[20, 0], [20, 7], [20, -7], [24, 3.5], [24, -3.5], [24, 10.5], [24, -10.5], [28, 0], [28, 7], [28, -7]], float)
RUNS = [('APF', s) for s in (1, 2, 3, 4)] + [('Hybrid-VS-APF', s) for s in (1, 2)] + \
       [(a, s) for a in ('Behavior-Based', 'Consensus-Based', 'Leader-Follower', 'Virtual-Structure') for s in (3, 4)]

def load(alg, sc):
    df = pd.read_csv(os.path.join(BASE, alg, str(sc), 'resultados.csv'))
    # cada iteração do laço registra os 8 drones em sequência -> índice de iteração
    df['it'] = np.arange(len(df)) // 8
    P = df.pivot_table(index='it', columns='Drone_ID', values=['Pos_N_Metros', 'Pos_E_Metros'])
    t = df.groupby('it')['Tempo_s'].first().values
    pos = np.stack([P['Pos_N_Metros'].values, P['Pos_E_Metros'].values], axis=2)  # (T, 8, 2)
    dist = df.pivot_table(index='it', columns='Drone_ID', values='Distancia_Percorrida_Acumulada_m').values
    return t, pos, dist

rows = []
for alg, sc in RUNS:
    t, pos, dist = load(alg, sc)
    T = len(t)
    dt = np.diff(t)
    cen = pos.mean(axis=1)
    # separação mínima entre pares de drones
    d = np.linalg.norm(pos[:, :, None, :] - pos[:, None, :, :], axis=3)
    iu = np.triu_indices(8, 1)
    sep_min_t = d[:, iu[0], iu[1]].min(axis=1)
    # distância a obstáculos (geometria real, cenários 1 e 2)
    dob = np.linalg.norm(pos[:, :, None, :] - OBS[None, None], axis=3).min(axis=2)  # (T,8) até o centro
    # deslocamento líquido e eficiência de trajeto
    desloc = np.linalg.norm(pos[-1] - pos[0], axis=1)
    percurso = dist[-1]
    efic = desloc / percurso
    # tempo para o centróide cruzar N=15 e N=35 (zona de obstáculos de N=18,5 a 29,5)
    def cross(n):
        k = np.argmax(cen[:, 0] >= n)
        return t[k] if cen[k, 0] >= n else np.nan
    r = dict(alg=alg, cen=sc, iters=T, dt_med=np.median(dt), t_fim=t[-1],
             N_ini=cen[0, 0], N_fim=cen[-1, 0], desloc_med=desloc.mean(), percurso_med=percurso.mean(),
             percurso_dp=percurso.std(ddof=1), efic_med=efic.mean(),
             v_media=percurso.mean() / t[-1],
             t_N15=cross(15), t_N35=cross(35),
             sep_min=sep_min_t.min(), sep_p5=np.percentile(sep_min_t, 5),
             obs_min_centro=dob.min(), modo_apf_frac=np.mean(dob < 5.0))
    if alg in OFFS:
        o = OFFS[alg] - OFFS[alg].mean(axis=0)
        rel = pos - cen[:, None, :]
        ef = np.linalg.norm(rel - o[None], axis=2).mean(axis=1)  # erro médio de forma (m), por instante
        r.update(EF_med=ef.mean(), EF_dp=ef.std(ddof=1), EF_p95=np.percentile(ef, 95), EF_max=ef.max(),
                 EF_final=ef[-5:].mean())
        if sc in (1, 2):
            zona = (cen[:, 0] > 12) & (cen[:, 0] < 36)
            r.update(EF_zona=ef[zona].mean(), EF_fora=ef[~zona].mean())
    rows.append(r)

df = pd.DataFrame(rows)
pd.set_option('display.width', 250, 'display.max_columns', 40, 'display.precision', 3)
print(df.to_string(index=False))
df.to_csv(sys.argv[2], index=False)
