"""Executa UMA missão padronizada (algoritmo x cenário x repetição) e grava os resultados.

Uso (PX4/Gazebo já em execução com os 8 drones):
    python3 missao.py --alg APF --cen 1 --rep 1 --saida resultados/APF/cen1/rep01
Teste sem simulador (modelo cinemático simplificado, só para validar o pipeline):
    python3 missao.py --alg APF --cen 1 --rep 1 --saida /tmp/teste --simulado

Fases: decolagem -> montagem da formação em V na origem, em altitudes separadas, e nivelamento
       a 10 m (FORA do cronômetro)
       -> navegação até o destino (cronometrada) -> pouso.
"""
import argparse, csv, json, math, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from config import (NUM_DRONES, ALTITUDE, PERIODO_LACO, ALVOS_INICIAIS, TEMPO_LIMITE_MISSAO,
                    MONTAGEM_TOL, MONTAGEM_MIN, MONTAGEM_MAX, ALTITUDES_MONTAGEM, MONTAGEM_TOL_ALT,
                    NIVELAMENTO_MAX, ALTITUDE_QUEDA, RAIO_CILINDRO, CENARIOS, obstaculos_do_cenario)
from leis import criar_lei

REF_LAT, REF_LON, R_TERRA = 47.397971057728974, 8.5461637398001464, 6371000.0


def gps_para_ned(lat, lon):
    n = math.radians(lat - REF_LAT) * R_TERRA
    e = math.radians(lon - REF_LON) * R_TERRA * math.cos(math.radians(REF_LAT))
    return n, e


def ned_para_gps(n, e):
    return (REF_LAT + math.degrees(n / R_TERRA),
            REF_LON + math.degrees(e / (R_TERRA * math.cos(math.radians(REF_LAT)))))


# ============================================================================ frota real (MAVSDK)
async def _worker(i, cmd_q, resp_q, pronto):
    from mavsdk import System
    drone = System(port=50050 + i)
    await drone.connect(system_address=f"udp://:{14540 + i}")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    async for h in drone.telemetry.health():
        if h.is_global_position_ok:
            break
    pronto.set()
    while True:
        cmd = cmd_q.get()
        try:
            if cmd[0] == 'decolar':
                await drone.action.arm()
                await drone.action.set_takeoff_altitude(cmd[1])
                await drone.action.takeoff()
            elif cmd[0] == 'estado':
                async for p in drone.telemetry.position():
                    lat, lon, alt = p.latitude_deg, p.longitude_deg, p.relative_altitude_m
                    break
                async for v in drone.telemetry.velocity_ned():
                    vn, ve = v.north_m_s, v.east_m_s
                    break
                resp_q.put((lat, lon, alt, vn, ve))
            elif cmd[0] == 'goto':
                lat, lon, alt = cmd[1]
                await drone.action.goto_location(lat, lon, alt, 0)
            elif cmd[0] == 'pousar':
                await drone.action.land()
            elif cmd[0] == 'sair':
                break
        except Exception as ex:  # registra e segue; o lote trata falhas pelo resumo
            print(f'[drone {i}] erro em {cmd[0]}: {ex}', flush=True)
            if cmd[0] == 'estado':
                resp_q.put(None)


def _processo(i, cmd_q, resp_q, pronto):
    import asyncio
    asyncio.run(_worker(i, cmd_q, resp_q, pronto))


class FrotaMAVSDK:
    def __init__(self, timeout_conexao=180):
        import multiprocessing as mp
        mp.set_start_method('spawn', force=True)
        self.cmd = [mp.Queue() for _ in range(NUM_DRONES)]
        self.resp = [mp.Queue() for _ in range(NUM_DRONES)]
        prontos = [mp.Event() for _ in range(NUM_DRONES)]
        self.procs = [mp.Process(target=_processo, args=(i, self.cmd[i], self.resp[i], prontos[i]), daemon=True)
                      for i in range(NUM_DRONES)]
        for p in self.procs:
            p.start()
        for i, ev in enumerate(prontos):
            if not ev.wait(timeout_conexao):
                raise RuntimeError(f'drone {i} não conectou em {timeout_conexao} s')

    def agora(self):
        return time.time()

    def dormir(self, s):
        time.sleep(s)

    def decolar(self, alts):
        for q, alt in zip(self.cmd, alts):
            q.put(('decolar', float(alt)))

    def estado(self):
        P, V, A = np.zeros((NUM_DRONES, 2)), np.zeros((NUM_DRONES, 2)), np.zeros(NUM_DRONES)
        for i in range(NUM_DRONES):
            self.cmd[i].put(('estado', None))
            while self.resp[i].qsize() > 1:
                self.resp[i].get_nowait()
            r = self.resp[i].get(timeout=15)
            if r is None:
                raise RuntimeError(f'telemetria indisponível no drone {i}')
            lat, lon, alt, vn, ve = r
            P[i] = gps_para_ned(lat, lon)
            V[i] = (vn, ve)
            A[i] = alt
        return P, V, A

    def goto(self, i, n, e, alt):
        lat, lon = ned_para_gps(n, e)
        self.cmd[i].put(('goto', (lat, lon, alt)))

    def pousar(self):
        for q in self.cmd:
            q.put(('pousar', None))

    def fechar(self):
        for q in self.cmd:
            q.put(('sair', None))
        time.sleep(2)
        for p in self.procs:
            if p.is_alive():
                p.terminate()


# ============================================================================ frota simulada (teste)
class FrotaSimulada:
    """Modelo cinemático grosseiro: cada drone segue o último goto com velocidade limitada,
    com vento opcional e ruído. NÃO substitui o Gazebo; serve só para testar o pipeline."""
    VMAX, DT_TELEMETRIA = 3.0, 0.12

    def __init__(self, cen, semente):
        self.rng = np.random.default_rng(semente)
        grade = np.array([[2.0 * (i % 4), -2.0 * (i // 4)] for i in range(NUM_DRONES)])
        self.P = grade + self.rng.uniform(-0.25, 0.25, (NUM_DRONES, 2))
        self.V = np.zeros((NUM_DRONES, 2))
        self.A = np.zeros(NUM_DRONES)
        self.alvo = self.P.copy()
        self.alt_alvo = np.zeros(NUM_DRONES)
        self.t = 0.0
        self.vento = {'nenhum': np.zeros(2), 'lateral': np.array([0.0, 0.4]), 'cauda': np.array([0.4, 0.0])}[CENARIOS[cen]['vento']]

    def agora(self):
        return self.t

    def dormir(self, s):
        passos = max(1, int(round(s / 0.05)))
        for _ in range(passos):
            d = self.alvo - self.P
            n = np.linalg.norm(d, axis=1, keepdims=True)
            v = np.where(n > 1e-9, d / np.maximum(n, 1e-9) * np.minimum(self.VMAX, n / 0.6), 0.0)
            v = v + self.vento * self.rng.uniform(0.5, 1.5) + self.rng.normal(0, 0.05, v.shape)
            self.V = 0.7 * self.V + 0.3 * v
            self.P = self.P + self.V * (s / passos)
            self.A += np.clip(self.alt_alvo - self.A, -0.15, 0.15)
        self.t += s

    def decolar(self, alts):
        self.alt_alvo = np.array(alts, float)

    def estado(self):
        self.dormir(self.DT_TELEMETRIA)
        return self.P.copy(), self.V.copy(), self.A.copy()

    def goto(self, i, n, e, alt):
        self.alvo[i] = (n, e)
        self.alt_alvo[i] = alt

    def pousar(self):
        self.alt_alvo = np.zeros(NUM_DRONES)

    def fechar(self):
        pass


# ============================================================================ missão
def verificar_queda(A, fase):
    """Queda antes do cronômetro não é falha do algoritmo: vira erro de infraestrutura e o lote repete."""
    caidos = np.flatnonzero(A < ALTITUDE_QUEDA)
    if len(caidos):
        raise RuntimeError(f'queda antes da navegação ({fase}): drones {caidos.tolist()}')


def executar(args):
    os.makedirs(args.saida, exist_ok=True)
    frota = FrotaSimulada(args.cen, args.semente) if args.simulado else FrotaMAVSDK()
    lei = criar_lei(args.alg, obstaculos_do_cenario(args.cen))
    resumo = dict(algoritmo=args.alg, cenario=args.cen, repeticao=args.rep, semente=args.semente,
                  mundo=CENARIOS[args.cen]['mundo'], vento=CENARIOS[args.cen]['vento'],
                  obstaculos=CENARIOS[args.cen]['obstaculos'], simulado=args.simulado,
                  inicio=time.strftime('%Y-%m-%d %H:%M:%S'))
    try:
        # --- decolagem, cada drone na sua altitude de montagem (as rotas até a formação se cruzam)
        frota.decolar(ALTITUDES_MONTAGEM)
        t0 = frota.agora()
        while True:
            frota.dormir(1.0)
            _, _, A = frota.estado()
            if (A > ALTITUDES_MONTAGEM - 1.0).all() or frota.agora() - t0 > 40:
                break
        resumo['decolagem_ok'] = bool((A > ALTITUDES_MONTAGEM - 1.0).all())
        verificar_queda(A, 'decolagem')

        # --- montagem da formação em altitudes separadas (fora do cronômetro)
        for i in range(NUM_DRONES):
            frota.goto(i, *ALVOS_INICIAIS[i], ALTITUDES_MONTAGEM[i])
        t0 = frota.agora()
        while True:
            frota.dormir(1.0)
            P, _, A = frota.estado()
            err = np.linalg.norm(P - ALVOS_INICIAIS, axis=1)
            dt = frota.agora() - t0
            if (dt >= MONTAGEM_MIN and (err < MONTAGEM_TOL).all()) or dt > MONTAGEM_MAX:
                break
        verificar_queda(A, 'montagem')
        if not (err < MONTAGEM_TOL).all():   # sem todos no lugar, descer poderia causar colisão
            raise RuntimeError(f'formação não montada em {MONTAGEM_MAX} s; erro máximo {err.max():.2f} m')

        # --- nivelamento: já nos seus lugares, todos vão à altitude da missão (fora do cronômetro)
        for i in range(NUM_DRONES):
            frota.goto(i, *ALVOS_INICIAIS[i], ALTITUDE)
        t1 = frota.agora()
        while True:
            frota.dormir(1.0)
            P, _, A = frota.estado()
            err = np.linalg.norm(P - ALVOS_INICIAIS, axis=1)
            nivelada = bool((err < MONTAGEM_TOL).all() and (np.abs(A - ALTITUDE) < MONTAGEM_TOL_ALT).all())
            if nivelada or frota.agora() - t1 > NIVELAMENTO_MAX:
                break
        verificar_queda(A, 'nivelamento')
        if not nivelada:
            raise RuntimeError(f'formação não nivelada em {NIVELAMENTO_MAX} s; altitudes {np.round(A, 1).tolist()}')
        resumo.update(montagem_ok=True, montagem_s=round(dt, 2), nivelamento_s=round(frota.agora() - t1, 2),
                      montagem_erro_max_m=round(float(err.max()), 3))

        # --- navegação cronometrada
        log, iters = [], []
        t_ini = frota.agora()
        it, motivo = 0, 'tempo_limite'
        obst, houve_acidente = obstaculos_do_cenario(args.cen), False
        while True:
            t = frota.agora() - t_ini
            try:
                P, V, A = frota.estado()
            except Exception as ex:
                # telemetria perdida depois de queda ou colisão é consequência do algoritmo: registra a
                # falha e salva o log, sem repetir. Sem acidente, é erro de infraestrutura (o lote repete).
                if not houve_acidente:
                    raise
                motivo = 'falha_navegacao'
                resumo['detalhe_falha'] = repr(ex)
                break
            houve_acidente = houve_acidente or bool((A < ALTITUDE_QUEDA).any()) or bool(
                len(obst) and (np.linalg.norm(P[:, None] - obst[None], axis=2) < RAIO_CILINDRO + 0.3).any())
            fim = lei.concluida(P)
            if fim:
                motivo = 'concluida'
            elif t > TEMPO_LIMITE_MISSAO:
                motivo = 'tempo_limite'
            if fim or t > TEMPO_LIMITE_MISSAO:
                for i in range(NUM_DRONES):
                    log.append([it, round(t, 4), i, *np.round(P[i], 4), round(A[i], 3), *np.round(V[i], 4),
                                '', '', '', int(lei.chegaram[i])])
                break
            w0, c0 = time.perf_counter(), time.thread_time()
            alvos, modos = lei.passo(P, V)
            calc_wall = (time.perf_counter() - w0) * 1000.0
            calc_cpu = (time.thread_time() - c0) * 1000.0
            enviar = np.ones(NUM_DRONES, bool) if args.alg == 'Behavior-Based' else ~lei.chegaram
            for i in range(NUM_DRONES):
                if enviar[i]:
                    frota.goto(i, alvos[i][0], alvos[i][1], ALTITUDE)
                log.append([it, round(t, 4), i, *np.round(P[i], 4), round(A[i], 3), *np.round(V[i], 4),
                            *np.round(alvos[i], 4), '' if modos is None else int(modos[i]), int(lei.chegaram[i])])
            iters.append([it, round(t, 4), round(calc_wall, 5), round(calc_cpu, 5),
                          '' if modos is None else int(modos.sum())])
            it += 1
            frota.dormir(PERIODO_LACO)

        tempo = frota.agora() - t_ini
        resumo.update(sucesso=motivo == 'concluida', motivo=motivo, tempo_missao_s=round(tempo, 3),
                      iteracoes=it, drones_chegaram=int(lei.chegaram.sum()),
                      drones_fora_zona_obst=int((P[:, 0] > 33.0).sum()))
        cw = np.array([r[2] for r in iters]) if iters else np.zeros(1)
        cc = np.array([r[3] for r in iters]) if iters else np.zeros(1)
        resumo.update(calc_wall_ms_media=float(cw.mean()), calc_wall_ms_dp=float(cw.std(ddof=1)) if len(cw) > 1 else 0.0,
                      calc_wall_ms_p95=float(np.percentile(cw, 95)), calc_wall_ms_max=float(cw.max()),
                      calc_cpu_ms_media=float(cc.mean()))

        with open(os.path.join(args.saida, 'log.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['iteracao', 'tempo_s', 'drone', 'pos_n', 'pos_e', 'alt', 'vel_n', 'vel_e',
                        'alvo_n', 'alvo_e', 'modo_apf', 'chegou'])
            w.writerows(log)
        with open(os.path.join(args.saida, 'iteracoes.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['iteracao', 'tempo_s', 'calc_wall_ms', 'calc_cpu_ms', 'n_drones_apf'])
            w.writerows(iters)

        frota.pousar()
        frota.dormir(8.0)
    except Exception as ex:
        resumo.update(sucesso=False, motivo=f'erro: {ex!r}')
        raise
    finally:
        resumo['fim'] = time.strftime('%Y-%m-%d %H:%M:%S')
        with open(os.path.join(args.saida, 'resumo.json'), 'w') as f:
            json.dump(resumo, f, indent=2, ensure_ascii=False)
        frota.fechar()
    return resumo


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--alg', required=True, choices=['APF', 'Behavior-Based', 'Consensus-Based',
                                                     'Leader-Follower', 'Virtual-Structure', 'Hybrid-VS-APF'])
    ap.add_argument('--cen', type=int, required=True, choices=sorted(CENARIOS))
    ap.add_argument('--rep', type=int, default=1)
    ap.add_argument('--semente', type=int, default=0)
    ap.add_argument('--saida', required=True)
    ap.add_argument('--simulado', action='store_true')
    r = executar(ap.parse_args())
    print(json.dumps(r, ensure_ascii=False))
