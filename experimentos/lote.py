"""Executa o plano experimental completo, sem intervenção manual.

Para cada (algoritmo, cenário, repetição), em ordem aleatória (semente fixa):
  1. encerra simulações anteriores;
  2. inicia o Gazebo (sem interface gráfica) e as 8 instâncias do PX4 SITL, com pequena variação
     aleatória nas posições de nascimento;
  3. roda missao.py com tempo limite;
  4. encerra a simulação e registra o andamento em <saida>/progresso.csv.
Execuções já concluídas (com resumo.json) são puladas: o lote pode ser interrompido e retomado.

Exemplos:
  python3 lote.py --listar                       # mostra o plano e a estimativa de duração
  python3 lote.py --teste                        # 1 repetição de cada algoritmo nos cenários 1 e 3
  python3 lote.py                                # plano completo
  python3 lote.py --simulado --saida /tmp/x      # valida o lote sem PX4 (modelo cinemático)
"""
import argparse, csv, glob, json, os, random, shutil, subprocess, sys, time, zlib

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from config import ALGORITMOS, CENARIOS, NUM_DRONES, TEMPO_LIMITE_MISSAO

SEM_DESVIO = {'Consensus-Based', 'Leader-Follower', 'Virtual-Structure'}  # não tratam obstáculos


def plano(args):
    p = []
    for alg in args.algs:
        for cen in args.cens:
            n = args.reps
            if CENARIOS[cen]['obstaculos'] and alg in SEM_DESVIO:
                n = min(n, args.reps_sem_desvio)
            for rep in range(1, n + 1):
                p.append((alg, cen, rep))
    rnd = random.Random(args.semente)
    rnd.shuffle(p)
    return p


def matar_sim():
    for cmd in (['pkill', '-x', 'px4'], ['pkill', '-f', 'gz sim'], ['pkill', '-f', 'mavsdk_server'],
                ['pkill', '-f', 'gz-sim']):
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(4)
    subprocess.run(['pkill', '-9', '-x', 'px4'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(['pkill', '-9', '-f', 'gz sim'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1)


def iniciar_sim(args, cen, semente, pasta_logs):
    """Equivalente ao multiples/*/start.sh, com o mundo do cenário e nascimento com ruído."""
    rnd = random.Random(semente)
    bin_px4 = os.path.join(args.px4_dir, 'build', 'px4_sitl_default', 'bin', 'px4')
    procs, poses = [], []
    for i in range(NUM_DRONES):
        row, col = i // 4, i % 4
        x = -2.0 * row + rnd.uniform(-0.25, 0.25)   # Leste
        y = 2.0 * col + rnd.uniform(-0.25, 0.25)    # Norte
        poses.append((round(x, 3), round(y, 3)))
        env = dict(os.environ, PX4_SYS_AUTOSTART='4001', PX4_GZ_WORLD=CENARIOS[cen]['mundo'],
                   PX4_SIM_MODEL='gz_x500', PX4_GZ_MODEL_POSE=f'{x:.3f},{y:.3f}',
                   PX4_SIM_HOST_ADDR='127.0.0.1', PX4_SIM_PORT=str(4560 + i),
                   PX4_SIM_QGC_PORT=str(14550 + i), PX4_SIM_MAVSDK_PORT=str(14540 + i))
        if not args.gui:
            env['HEADLESS'] = '1'
        log = open(os.path.join(pasta_logs, f'px4_{i}.log'), 'w')
        procs.append(subprocess.Popen([bin_px4, '-i', str(i)], cwd=args.px4_dir, env=env,
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        time.sleep(20 if i == 0 else 2)
    time.sleep(args.espera_extra)
    return procs, poses


def copiar_mundos(args):
    destino = os.path.join(args.px4_dir, 'Tools', 'simulation', 'gz', 'worlds')
    if not os.path.isdir(destino):
        sys.exit(f'pasta de mundos do PX4 não encontrada: {destino} (use --px4-dir)')
    origem = os.path.join(AQUI, '..', 'worlds')
    for f in glob.glob(os.path.join(origem, '*.sdf')) + glob.glob(os.path.join(AQUI, 'worlds', '*.sdf')):
        shutil.copy(f, destino)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--px4-dir', default=os.path.expanduser('~/PX4-Autopilot'))
    ap.add_argument('--saida', default=os.path.join(AQUI, 'resultados'))
    ap.add_argument('--algs', nargs='+', default=ALGORITMOS, choices=ALGORITMOS)
    ap.add_argument('--cens', nargs='+', type=int, default=[1, 2, 3, 4], choices=sorted(CENARIOS))
    ap.add_argument('--reps', type=int, default=10)
    ap.add_argument('--reps-sem-desvio', type=int, default=3,
                    help='repetições dos algoritmos sem desvio nos cenários com obstáculos')
    ap.add_argument('--semente', type=int, default=2026)
    ap.add_argument('--teste', action='store_true', help='1 repetição de cada algoritmo nos cenários 1 e 3')
    ap.add_argument('--listar', action='store_true')
    ap.add_argument('--simulado', action='store_true')
    ap.add_argument('--gui', action='store_true', help='abre a interface do Gazebo (mais lento)')
    ap.add_argument('--espera-extra', type=float, default=10.0, help='s após iniciar o PX4, antes da missão')
    ap.add_argument('--tentativas', type=int, default=2, help='novas tentativas em caso de erro de infraestrutura')
    ap.add_argument('--apagar-ulogs', action='store_true', help='apaga os .ulg do PX4 após cada execução')
    args = ap.parse_args()
    if args.teste:
        args.reps, args.reps_sem_desvio, args.cens = 1, 1, [1, 3]
        args.saida = args.saida.rstrip('/') + '_teste'

    p = plano(args)
    est_h = len(p) * (4.0 if not args.simulado else 0.05) / 60
    print(f'{len(p)} execuções planejadas; estimativa ~{est_h:.1f} h. Saída: {args.saida}')
    if args.listar:
        for alg, cen, rep in sorted(p):
            print(f'  {alg:18s} cen{cen} rep{rep:02d}')
        return

    os.makedirs(args.saida, exist_ok=True)
    if not args.simulado:
        copiar_mundos(args)
    prog = os.path.join(args.saida, 'progresso.csv')
    novo = not os.path.exists(prog)
    with open(os.path.join(args.saida, 'plano.json'), 'w') as f:
        json.dump(dict(vars(args), plano=p), f, indent=1, ensure_ascii=False)

    for k, (alg, cen, rep) in enumerate(p, 1):
        saida = os.path.join(args.saida, alg, f'cen{cen}', f'rep{rep:02d}')
        res = os.path.join(saida, 'resumo.json')
        if os.path.exists(res):
            with open(res) as f:
                r = json.load(f)
            if not str(r.get('motivo', '')).startswith('erro'):
                continue
        semente = zlib.crc32(f'{alg}|{cen}|{rep}|{args.semente}'.encode()) % (2 ** 31)
        for tentativa in range(1, args.tentativas + 2):
            os.makedirs(saida, exist_ok=True)
            t0 = time.time()
            print(f'[{k}/{len(p)}] {alg} cen{cen} rep{rep:02d} (tentativa {tentativa}) {time.strftime("%H:%M:%S")}', flush=True)
            poses = None
            try:
                if not args.simulado:
                    matar_sim()
                    _, poses = iniciar_sim(args, cen, semente, saida)
                cmd = [sys.executable, os.path.join(AQUI, 'missao.py'), '--alg', alg, '--cen', str(cen),
                       '--rep', str(rep), '--semente', str(semente), '--saida', saida]
                if args.simulado:
                    cmd.append('--simulado')
                with open(os.path.join(saida, 'missao.out'), 'w') as out:
                    rc = subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT,
                                        timeout=TEMPO_LIMITE_MISSAO + 400).returncode
            except subprocess.TimeoutExpired:
                rc = 'timeout'
            finally:
                if not args.simulado:
                    matar_sim()
            r = {}
            if os.path.exists(res):
                with open(res) as f:
                    r = json.load(f)
            r_lote = dict(tentativa=tentativa, retorno=rc, duracao_total_s=round(time.time() - t0, 1),
                          poses_nascimento=poses)
            with open(os.path.join(saida, 'lote.json'), 'w') as f:
                json.dump(r_lote, f, indent=1)
            with open(prog, 'a', newline='') as f:
                w = csv.writer(f)
                if novo:
                    w.writerow(['quando', 'algoritmo', 'cenario', 'rep', 'tentativa', 'retorno', 'sucesso',
                                'motivo', 'tempo_missao_s', 'duracao_total_s'])
                    novo = False
                w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), alg, cen, rep, tentativa, rc, r.get('sucesso'),
                            r.get('motivo'), r.get('tempo_missao_s'), r_lote['duracao_total_s']])
            print(f'    -> {r.get("motivo")} | tempo {r.get("tempo_missao_s")} s | {r_lote["duracao_total_s"]} s no total', flush=True)
            if args.apagar_ulogs and not args.simulado:
                for f in glob.glob(os.path.join(args.px4_dir, 'build', 'px4_sitl_default', 'rootfs', '**', '*.ulg'),
                                   recursive=True):
                    os.remove(f)
            # px4_*.log só interessam em caso de falha
            if r.get('sucesso') is not None and not str(r.get('motivo', '')).startswith('erro'):
                for f in glob.glob(os.path.join(saida, 'px4_*.log')):
                    os.remove(f)
                break
    print('Lote concluído.')


if __name__ == '__main__':
    main()
