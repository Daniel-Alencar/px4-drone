"""Leis de controle dos seis algoritmos, portadas de multiples/*/controller.py.

Os ganhos e a lógica de cada algoritmo são os mesmos dos controladores originais; o que foi
padronizado é a MISSÃO (partida, destino, critério de chegada, cronômetro), definida em config.py.

Interface comum:
    lei = criar_lei(nome, obstaculos)
    alvos, modos = lei.passo(P, V)   # P, V: arrays (8, 2) com posição e velocidade N/E
    lei.concluida(P) -> bool
`alvos` são os próximos pontos (N, E) enviados por goto; `modos` (0 = VS, 1 = APF) só no híbrido.
"""
import numpy as np
from config import (NUM_DRONES, OFFSETS_V, ORIGEM, DESTINO, ALVOS_FINAIS, CENTRO_FINAL,
                    TOLERANCIA_CHEGADA, TOLERANCIA_CENTRO_BB, RAIO_CILINDRO)


class Lei:
    nome = ''

    def __init__(self, obstaculos):
        self.obs = np.asarray(obstaculos, float).reshape(-1, 2)
        self.chegaram = np.zeros(NUM_DRONES, bool)

    def atualizar_chegada(self, P):
        d = np.linalg.norm(ALVOS_FINAIS - P, axis=1)
        self.chegaram |= d < TOLERANCIA_CHEGADA

    def concluida(self, P):
        self.atualizar_chegada(P)
        return bool(self.chegaram.all())


# ----------------------------------------------------------------------------- APF
def forca_apf(p, alvo, outros, obstaculos, k_att, k_rep, d_obs, k_rep_drone, d_drone, max_step):
    v_att = alvo - p
    d_alvo = np.linalg.norm(v_att)
    f_att = k_att * (v_att / d_alvo) if d_alvo > 0.1 else np.zeros(2)
    f_rep = np.zeros(2)
    for p_obs in obstaculos:
        v = p - p_obs
        if abs(v[1]) < 0.2 and abs(v[0]) > 0:   # truque da colinearidade (original)
            v[1] += 0.5
        d = np.linalg.norm(v)
        if 0.1 < d < d_obs:
            f_rep += k_rep * ((1.0 / d) - (1.0 / d_obs)) * (1.0 / d ** 3) * v
    for p_j in outros:
        v = p - p_j
        d = np.linalg.norm(v)
        if 0.1 < d < d_drone:
            f_rep += k_rep_drone * ((1.0 / d) - (1.0 / d_drone)) * (1.0 / d ** 3) * v
    f = f_att + f_rep
    n = np.linalg.norm(f)
    return f / n * max_step if n > max_step else f


class APF(Lei):
    nome = 'APF'
    K_ATT, K_REP, D_OBS, MAX_STEP, D_DRONE = 5.0, 500.0, 3.0, 1.0, 1.8

    def passo(self, P, V):
        alvos = P.copy()
        for i in range(NUM_DRONES):
            if self.chegaram[i]:
                continue
            outros = [P[j] for j in range(NUM_DRONES) if j != i]
            alvos[i] = P[i] + forca_apf(P[i], ALVOS_FINAIS[i], outros, self.obs, self.K_ATT, self.K_REP,
                                        self.D_OBS, self.K_REP * 0.5, self.D_DRONE, self.MAX_STEP)
        return alvos, None


# ----------------------------------------------------------------------------- Behavior-Based
class BehaviorBased(Lei):
    nome = 'Behavior-Based'
    W_SEP, W_OBS, W_COH, W_ALI, W_GOAL = 15.0, 15.0, 0.1, 2.0, 5.0
    MAX_STEP, RAIO_VISAO_OBS = 1.0, 3.0

    def passo(self, P, V):
        alvos = P.copy()
        for i in range(NUM_DRONES):
            p_i, v_i = P[i], V[i]
            f_sep, f_obs, f_coh, f_ali = np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2)
            for p_obs in self.obs:
                v = p_i - p_obs
                if abs(v[1]) < 0.2 and abs(v[0]) > 0:
                    v[1] += 1.0
                dc = np.linalg.norm(v)
                db = max(dc - RAIO_CILINDRO, 0.1)
                if dc < self.RAIO_VISAO_OBS:
                    f_obs += v / db ** 3
            viz = [j for j in range(NUM_DRONES) if j != i]
            for j in viz:
                v = p_i - P[j]
                d = max(np.linalg.norm(v), 0.1)
                f_sep += v / d ** 2
                f_coh += P[j] - p_i
                f_ali += V[j] - v_i
            f_coh /= len(viz)
            f_ali /= len(viz)
            f_goal = CENTRO_FINAL - p_i
            ng = np.linalg.norm(f_goal)
            if ng > 0:
                f_goal = f_goal / ng
            u = self.W_SEP * f_sep + self.W_OBS * f_obs + self.W_COH * f_coh + self.W_ALI * f_ali + self.W_GOAL * f_goal
            nu = np.linalg.norm(u)
            if nu > self.MAX_STEP:
                u = u / nu * self.MAX_STEP
            alvos[i] = p_i + u
        return alvos, None

    def concluida(self, P):
        # sem posições-alvo individuais: centro de massa no centro do destino (como no original)
        # e todos os drones fora da zona de obstáculos
        self.atualizar_chegada(P)
        return bool(np.linalg.norm(P.mean(axis=0) - CENTRO_FINAL) < TOLERANCIA_CENTRO_BB
                    and (P[:, 0] > 33.0).all())


# ----------------------------------------------------------------------------- Consensus-Based
class ConsensusBased(Lei):
    nome = 'Consensus-Based'
    K_CONSENSUS, K_GOAL, MAX_STEP = 0.5, 3.0, 1.0
    A = np.ones((NUM_DRONES, NUM_DRONES)) - np.eye(NUM_DRONES)

    def passo(self, P, V):
        alvos = P.copy()
        for i in range(NUM_DRONES):
            if self.chegaram[i]:
                continue
            soma = np.zeros(2)
            for j in range(NUM_DRONES):
                if self.A[i, j] > 0:
                    soma += self.A[i, j] * ((P[i] - OFFSETS_V[i]) - (P[j] - OFFSETS_V[j]))
            f_goal = ALVOS_FINAIS[i] - P[i]
            ng = np.linalg.norm(f_goal)
            if ng > 0:
                f_goal = f_goal / ng
            u = -self.K_CONSENSUS * soma + self.K_GOAL * f_goal
            nu = np.linalg.norm(u)
            if nu > self.MAX_STEP:
                u = u / nu * self.MAX_STEP
            alvos[i] = P[i] + u
        return alvos, None


# ----------------------------------------------------------------------------- Leader-Follower
class LeaderFollower(Lei):
    nome = 'Leader-Follower'
    KP, MAX_STEP = 1.0, 1.0

    def passo(self, P, V):
        alvos = P.copy()
        p_l = P[0]
        f = DESTINO - p_l
        d = np.linalg.norm(f)
        u_l = f / d * self.MAX_STEP if d > 0.1 else np.zeros(2)
        alvos[0] = p_l + u_l
        for i in range(1, NUM_DRONES):
            if self.chegaram[i]:
                continue
            u = u_l + self.KP * ((p_l + OFFSETS_V[i]) - P[i])
            nu = np.linalg.norm(u)
            if nu > self.MAX_STEP:
                u = u / nu * self.MAX_STEP
            alvos[i] = P[i] + u
        return alvos, None


# ----------------------------------------------------------------------------- Virtual Structure
class VirtualStructure(Lei):
    nome = 'Virtual-Structure'
    VIRTUAL_STEP = 0.8

    def __init__(self, obstaculos):
        super().__init__(obstaculos)
        self.pv = ORIGEM.astype(float).copy()

    def passo(self, P, V):
        f = DESTINO - self.pv
        d = np.linalg.norm(f)
        self.pv = self.pv + f / d * min(self.VIRTUAL_STEP, d) if d > 0.1 else DESTINO.astype(float).copy()
        alvos = self.pv + OFFSETS_V
        alvos[self.chegaram] = P[self.chegaram]
        return alvos, None


# ----------------------------------------------------------------------------- Híbrido VS-APF
class HybridVSAPF(Lei):
    nome = 'Hybrid-VS-APF'
    GATILHO_APF = 5.0
    K_ATT, K_REP, D_OBS, MAX_STEP, D_DRONE = 5.0, 500.0, 3.0, 1.0, 1.8
    VIRTUAL_STEP = 0.8
    WAYPOINT = np.array([40.0, 0.0])

    def __init__(self, obstaculos):
        super().__init__(obstaculos)
        self.pv = ORIGEM.astype(float).copy()
        self.alvo_virtual = self.WAYPOINT.copy()

    def passo(self, P, V):
        # waypoint adaptativo (original): o centro virtual desacelera se a formação se desfaz
        erro = np.linalg.norm(P - (self.pv + OFFSETS_V), axis=1).mean()
        vel = self.VIRTUAL_STEP if erro < 3.0 else (self.VIRTUAL_STEP * 0.5 if erro < 8.0 else self.VIRTUAL_STEP * 0.2)
        if (np.linalg.norm(self.alvo_virtual - self.pv) < 0.1 and erro < 1.5
                and np.array_equal(self.alvo_virtual, self.WAYPOINT)):
            self.alvo_virtual = DESTINO.astype(float).copy()
        f = self.alvo_virtual - self.pv
        d = np.linalg.norm(f)
        self.pv = self.pv + f / d * min(vel, d) if d > 0.1 else self.alvo_virtual.copy()

        alvos = P.copy()
        modos = np.zeros(NUM_DRONES, int)
        for i in range(NUM_DRONES):
            if self.chegaram[i]:
                continue
            assento = self.pv + OFFSETS_V[i]
            d_obs = np.linalg.norm(self.obs - P[i], axis=1).min() if len(self.obs) else np.inf
            if d_obs < self.GATILHO_APF:
                outros = [P[j] for j in range(NUM_DRONES) if j != i]
                alvos[i] = P[i] + forca_apf(P[i], assento, outros, self.obs, self.K_ATT, self.K_REP,
                                            self.D_OBS, self.K_REP * 0.8, self.D_DRONE, self.MAX_STEP)
                modos[i] = 1
            else:
                alvos[i] = assento
        return alvos, modos


LEIS = {c.nome: c for c in (APF, BehaviorBased, ConsensusBased, LeaderFollower, VirtualStructure, HybridVSAPF)}


def criar_lei(nome, obstaculos):
    return LEIS[nome](obstaculos)
