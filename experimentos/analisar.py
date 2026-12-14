"""Calcula as métricas de cada execução e agrega por algoritmo x cenário (média ± desvio padrão).

Uso:  python3 analisar.py [--resultados resultados] [--bench 30]
Gera em <resultados>/analise/:
  metricas_por_execucao.csv   uma linha por execução
  resumo_por_condicao.csv     média, dp e n por algoritmo x cenário
  resumo_por_condicao.md      tabela pronta para conferência ("média ± dp")
  custo_offline.csv           (com --bench) custo das leis reexecutadas offline sobre os logs
"""
import argparse, glob, json, os, sys, time
import numpy as np, pandas as pd

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from config import (NUM_DRONES, OFFSETS_V, OBSTACULOS, RAIO_CILINDRO, N_SAIDA_OBSTACULOS, CENARIOS,
                    obstaculos_do_cenario)
from leis import criar_lei

LIM_COLISAO_DRONES = 0.6   # m entre centros (x500: ~0,5 m de envergadura entre motores)
LIM_COLISAO_OBST = 0.3     # m de folga até a superfície do cilindro


def carregar(pasta):
    with open(os.path.join(pasta, 'resumo.json')) as f:
        r = json.load(f)
    log = os.path.join(pasta, 'log.csv')
    if not os.path.exists(log):
        return r, None, None
    df = pd.read_csv(log)
    it = pd.read_csv(os.path.join(pasta, 'iteracoes.csv'))
    return r, df, it


def matrizes(df):
    df = df.sort_values(['iteracao', 'drone'])
    t = df.groupby('iteracao')['tempo_s'].first().values
    P = np.stack([df.pivot(index='iteracao', columns='drone', values=c).values for c in ('pos_n', 'pos_e')], axis=2)
    V = np.stack([df.pivot(index='iteracao', columns='drone', values=c).values for c in ('vel_n', 'vel_e')], axis=2)
    return t, P, V, df


def metricas(r, df, it):
    m = dict(algoritmo=r['algoritmo'], cenario=r['cenario'], repeticao=r['repeticao'],
             sucesso=bool(r.get('sucesso')), motivo=r.get('motivo'), montagem_ok=r.get('montagem_ok'),
             drones_chegaram=r.get('drones_chegaram'), drones_fora_zona_obst=r.get('drones_fora_zona_obst'))
    if df is None:
        return m
    t, P, V, df = matrizes(df)
    m['tempo_missao_s'] = r['tempo_missao_s'] if m['sucesso'] else np.nan
    # tempo de travessia: até TODOS os drones passarem de N = 33 m (independe do critério de chegada)
    fora = (P[:, :, 0] > N_SAIDA_OBSTACULOS).all(axis=1)
    m['tempo_travessia_s'] = t[np.argmax(fora)] if fora.any() else np.nan
    # trajetória
    passo = np.linalg.norm(np.diff(P, axis=0), axis=2)          # (T-1, 8)
    percurso = passo.sum(axis=0)
    desloc = np.linalg.norm(P[-1] - P[0], axis=1)
    m['percurso_medio_m'] = percurso.mean()
    m['eficiencia_trajeto'] = np.mean(desloc / np.maximum(percurso, 1e-9))
    m['velocidade_media_ms'] = percurso.mean() / max(t[-1], 1e-9)
    # separação entre drones
    d = np.linalg.norm(P[:, :, None, :] - P[:, None, :, :], axis=3)
    iu = np.triu_indices(NUM_DRONES, 1)
    sep = d[:, iu[0], iu[1]].min(axis=1)
    m['separacao_min_m'] = sep.min()
    m['frac_tempo_sep_menor_1m'] = np.mean(sep < 1.0)
    m['colisao_entre_drones'] = bool(sep.min() < LIM_COLISAO_DRONES)
    # obstáculos
    obs = obstaculos_do_cenario(r['cenario'])
    if len(obs):
        dob = np.linalg.norm(P[:, :, None, :] - obs[None, None], axis=3).min(axis=2) - RAIO_CILINDRO
        m['folga_min_obstaculo_m'] = dob.min()
        m['colisao_obstaculo'] = bool(dob.min() < LIM_COLISAO_OBST)
        m['drones_com_colisao_obst'] = int((dob.min(axis=0) < LIM_COLISAO_OBST).sum())
    # erro de forma da formação em V (após remover a translação; mesmo cálculo para todos)
    o = OFFSETS_V - OFFSETS_V.mean(axis=0)
    ef = np.linalg.norm((P - P.mean(axis=1, keepdims=True)) - o[None], axis=2).mean(axis=1)
    m['erro_formacao_medio_m'] = ef.mean()
    m['erro_formacao_max_m'] = ef.max()
    m['erro_formacao_final_m'] = ef[-1]
    if len(obs):
        cen = P.mean(axis=1)[:, 0]
        zona = (cen > 12) & (cen < 36)
        m['erro_formacao_zona_obst_m'] = ef[zona].mean() if zona.any() else np.nan
    # híbrido: fração de drone-iterações no modo APF
    if df['modo_apf'].notna().any():
        m['frac_modo_apf'] = df['modo_apf'].dropna().astype(float).mean()
    # custo computacional registrado durante a simulação
    m['calc_wall_ms_media'] = it['calc_wall_ms'].mean()
    m['calc_wall_ms_p95'] = it['calc_wall_ms'].quantile(0.95)
    m['calc_wall_ms_max'] = it['calc_wall_ms'].max()
    m['calc_cpu_ms_media'] = it['calc_cpu_ms'].mean()
    return m


def bench_offline(pastas, repeticoes):
    """Reexecuta cada lei sobre as posições/velocidades registradas, fora do simulador."""
    linhas = []
    for pasta in pastas:
        r, df, _ = carregar(pasta)
        if df is None:
            continue
        _, P, V, _ = matrizes(df)
        tempos = []
        for _ in range(repeticoes):
            lei = criar_lei(r['algoritmo'], obstaculos_do_cenario(r['cenario']))
            for k in range(len(P) - 1):
                lei.atualizar_chegada(P[k])
                w0 = time.perf_counter()
                lei.passo(P[k], V[k])
                tempos.append((time.perf_counter() - w0) * 1000.0)
        tempos = np.array(tempos)
        linhas.append(dict(algoritmo=r['algoritmo'], cenario=r['cenario'], repeticao=r['repeticao'],
                           n_chamadas=len(tempos), offline_ms_media=tempos.mean(),
                           offline_ms_dp=tempos.std(ddof=1), offline_ms_p95=np.percentile(tempos, 95)))
    return pd.DataFrame(linhas)


def fmt(media, dp, n, casas=2):
    if np.isnan(media):
        return '—'
    return f'{media:.{casas}f} ± {dp:.{casas}f}' if n > 1 else f'{media:.{casas}f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--resultados', default=os.path.join(AQUI, 'resultados'))
    ap.add_argument('--bench', type=int, default=0, help='repetições do benchmark offline (0 = não roda)')
    a = ap.parse_args()
    pastas = sorted(os.path.dirname(p) for p in glob.glob(os.path.join(a.resultados, '*', 'cen*', 'rep*', 'resumo.json')))
    if not pastas:
        sys.exit(f'nenhum resumo.json em {a.resultados}')
    saida = os.path.join(a.resultados, 'analise')
    os.makedirs(saida, exist_ok=True)

    M = pd.DataFrame([metricas(*carregar(p)) for p in pastas])
    M = M[~M['motivo'].astype(str).str.startswith('erro')]   # falhas de infraestrutura não entram
    M.to_csv(os.path.join(saida, 'metricas_por_execucao.csv'), index=False)

    num = [c for c in M.columns if c not in ('algoritmo', 'cenario', 'repeticao', 'motivo')]
    M[num] = M[num].astype(float)
    g = M.groupby(['algoritmo', 'cenario'])
    R = g[num].agg(['mean', 'std', 'count'])
    R.columns = [f'{c}_{s}' for c, s in R.columns]
    R.insert(0, 'n_execucoes', g.size())
    R.to_csv(os.path.join(saida, 'resumo_por_condicao.csv'))

    cols = [('Sucesso (%)', 'sucesso', 100, 0), ('Tempo de missão (s)', 'tempo_missao_s', 1, 1),
            ('Travessia (s)', 'tempo_travessia_s', 1, 1), ('Percurso (m)', 'percurso_medio_m', 1, 1),
            ('Eficiência', 'eficiencia_trajeto', 1, 2), ('Erro de formação (m)', 'erro_formacao_medio_m', 1, 2),
            ('Sep. mín. (m)', 'separacao_min_m', 1, 2), ('Folga obst. (m)', 'folga_min_obstaculo_m', 1, 2),
            ('Cálculo (ms)', 'calc_wall_ms_media', 1, 3), ('Modo APF (%)', 'frac_modo_apf', 100, 0)]
    linhas = ['| Algoritmo | Cen. | n | ' + ' | '.join(c[0] for c in cols) + ' |',
              '|' + '---|' * (3 + len(cols))]
    for (alg, cen), row in R.iterrows():
        cel = []
        for _, c, k, casas in cols:
            if f'{c}_mean' not in row:
                cel.append('—'); continue
            cel.append(fmt(row[f'{c}_mean'] * k, (row[f'{c}_std'] if not np.isnan(row[f'{c}_std']) else 0) * k,
                           int(row[f'{c}_count']), casas))
        linhas.append(f'| {alg} | {int(cen)} | {int(row["n_execucoes"])} | ' + ' | '.join(cel) + ' |')
    md = '\n'.join(linhas)
    with open(os.path.join(saida, 'resumo_por_condicao.md'), 'w') as f:
        f.write(md + '\n')
    print(md)

    if a.bench:
        B = bench_offline([p for p in pastas if os.path.exists(os.path.join(p, 'log.csv'))], a.bench)
        B.to_csv(os.path.join(saida, 'custo_offline.csv'), index=False)
        print('\nCusto offline (ms por iteração, média das execuções):')
        print(B.groupby(['algoritmo', 'cenario'])[['offline_ms_media', 'offline_ms_dp']].mean().round(4).to_string())


if __name__ == '__main__':
    main()
