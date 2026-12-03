"""Cinemática inversa NUMÉRICA do iiwa (DLS iterativo pela jacobiana).

Por que numérica: o iiwa tem 7 juntas para uma pose de 6 coordenadas, então
cada pose alcançável tem INFINITAS soluções (o "ângulo do cotovelo" pode girar
em torno da reta ombro–punho sem mexer a ferramenta). Além disso há ramos
discretos, como na KUKA: os sinais de q2 (ombro), q4 (cotovelo) e q6 (punho)
formam o "Status" do robô. Este código escolhe UMA solução assim:

1. o ramo pedido (sinais de q2, q4, q6), se informado;
2. dentro do ramo, a solução mais próxima da configuração de referência
   (por padrão, a semente), puxando q para ela no espaço nulo de J.

Pose inalcançável e limite de junta geram exceção com o motivo, nunca um q
silenciosamente errado.
"""
import numpy as np

from .fk import fkine
from .jacobiana import jacobiana
from .lie import log_so3
from .modelo import (D_COTOVELO_PUNHO, D_OMBRO_COTOVELO, D_PUNHO_FLANGE, OMBRO,
                     Q_HOME, Q_MAX, Q_MIN)


class IKErro(Exception):
    """A IK não encontrou solução válida. `motivo` diz por quê."""

    def __init__(self, motivo, detalhe=""):
        super().__init__(f"{motivo}: {detalhe}" if detalhe else motivo)
        self.motivo = motivo


def erro_pose(T_d, T):
    """e = [p_d - p ; log(R_d Rᵀ)] (m e rad), na base."""
    return np.concatenate([T_d[:3, 3] - T[:3, 3], log_so3(T_d[:3, :3] @ T[:3, :3].T)])


def ramo_de(q, tol=1e-6):
    """Sinais (s2, s4, s6) de q2, q4, q6; 0 = exatamente sobre a singularidade."""
    return tuple(int(np.sign(x)) if abs(x) > tol else 0 for x in (q[1], q[3], q[5]))


def checar_alcance(T_d):
    """Teste geométrico antes de iterar.

    O centro do punho fica D_PUNHO_FLANGE atrás da flange, no eixo z da
    ferramenta. A distância ombro–punho só depende de q4:
        d² = a² + b² + 2ab·cos(q4),  a = 0,42 m, b = 0,40 m.
    Com |q4| ≤ 120°, d precisa estar entre d(120°) = 0,41 m e d(0) = 0,82 m.
    """
    p_punho = T_d[:3, 3] - D_PUNHO_FLANGE * T_d[:3, 2]
    d = np.linalg.norm(p_punho - OMBRO)
    a, b = D_OMBRO_COTOVELO, D_COTOVELO_PUNHO
    d_max = a + b
    d_min = np.sqrt(a * a + b * b + 2 * a * b * np.cos(Q_MAX[3]))
    if d > d_max + 1e-9:
        raise IKErro("inalcançável", f"centro do punho a {d:.4f} m do ombro (máx. {d_max:.2f} m)")
    if d < d_min - 1e-9:
        raise IKErro("limite de junta",
                     f"punho a {d:.4f} m do ombro exigiria |q4| > {np.degrees(Q_MAX[3]):.0f}°")
    return d


def _semente(ramo, rng):
    """Semente aleatória dentro dos limites, já com os sinais do ramo pedido."""
    q = rng.uniform(0.95 * Q_MIN, 0.95 * Q_MAX)
    if ramo is not None:
        for idx, s in zip((1, 3, 5), ramo):
            if s != 0:
                q[idx] = s * rng.uniform(0.1, 0.95 * Q_MAX[idx])
    return q


def ikine(T_d, q0=None, ramo=None, q_ref=None, tol_p=5e-6, tol_o=5e-6,
          max_iter=200, tentativas=40, lam=0.02, k_nulo=0.1, semente=0):
    """Resolve fkine(q) = T_d.

    T_d      pose desejada 4x4 da flange.
    q0       semente (padrão: repouso). Novas sementes aleatórias se falhar.
    ramo     (s2, s4, s6) desejado, ex.: (1, -1, 1). None = qualquer um.
    q_ref    configuração de referência para escolher entre as infinitas
             soluções (padrão: q0).
    Devolve (q, info) com info = {iteracoes, erro_p, erro_o, ramo, tentativa}.
    Lança IKErro("inalcançável" | "limite de junta" | "não convergiu" | "ramo indisponível").
    """
    checar_alcance(T_d)
    rng = np.random.default_rng(semente)
    q0 = np.array(Q_HOME if q0 is None else q0, dtype=float)
    q_ref = q0.copy() if q_ref is None else np.array(q_ref, dtype=float)
    melhor = (np.inf, None)
    it_total = 0
    for tentativa in range(tentativas):
        q = q0.copy() if tentativa == 0 else _semente(ramo, rng)
        if ramo is not None and tentativa == 0:
            for idx, s in zip((1, 3, 5), ramo):
                if s != 0 and np.sign(q[idx]) != s:
                    q[idx] = s * max(abs(q[idx]), 0.3)
        for k in range(max_iter):
            it_total += 1
            T = fkine(q)
            e = erro_pose(T_d, T)
            ep, eo = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
            if ep < tol_p and eo < tol_o:
                if ramo is not None and any(s != 0 and np.sign(q[i]) != s
                                            for i, s in zip((1, 3, 5), ramo)):
                    break   # convergiu no ramo errado: tenta outra semente
                return q, {"iteracoes": k, "iteracoes_total": it_total, "erro_p": ep,
                           "erro_o": eo, "ramo": ramo_de(q), "tentativa": tentativa}
            if ep + eo < melhor[0]:
                melhor = (ep + eo, q.copy())
            J = jacobiana(q)
            # DLS com amortecimento variável: λ só cresce perto de singularidade
            U, sv, Vt = np.linalg.svd(J)
            l2 = 0.0 if sv[-1] > 0.05 else lam ** 2 * (1 - (sv[-1] / 0.05) ** 2)
            J_dls = Vt.T[:, :6] @ np.diag(sv / (sv ** 2 + l2)) @ U.T
            dq = J_dls @ e          # Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
            # puxão para q_ref no espaço nulo EXATO de J (não altera a pose em 1ª ordem)
            n_nulo = Vt[6]
            dq += n_nulo * (n_nulo @ (k_nulo * (q_ref - q)))
            # passo limitado (evita saltos grandes longe da solução)
            n = np.linalg.norm(dq)
            if n > 0.5:
                dq *= 0.5 / n
            q = np.clip(q + dq, Q_MIN, Q_MAX)   # projeção nos limites de junta
    if ramo is not None and melhor[1] is not None:
        raise IKErro("ramo indisponível",
                     f"nenhuma solução no ramo {ramo} dentro dos limites após {tentativas} sementes")
    raise IKErro("não convergiu",
                 f"melhor erro {melhor[0]:.2e} após {tentativas} sementes (limite de junta no caminho?)")


def todas_as_solucoes(T_d, q_ref=None):
    """Tenta os 8 ramos (s2, s4, s6) e devolve {ramo: q} dos que existem."""
    sols = {}
    for s2 in (1, -1):
        for s4 in (1, -1):
            for s6 in (1, -1):
                try:
                    q, _ = ikine(T_d, q0=q_ref, ramo=(s2, s4, s6), tentativas=30)
                    sols[(s2, s4, s6)] = q
                except IKErro:
                    pass
    return sols
