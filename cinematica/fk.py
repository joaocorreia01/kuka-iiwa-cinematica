"""Cinemática direta por Denavit–Hartenberg clássico."""
import numpy as np

from .modelo import DH, N_JUNTAS


def matriz_dh(a, alpha, d, theta):
    """A = Rot_z(θ) · Trans_z(d) · Trans_x(a) · Rot_x(α)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def frames(q):
    """Lista [T_0^0, T_0^1, ..., T_0^7]: pose de cada frame DH na base."""
    T = np.eye(4)
    out = [T]
    for i in range(N_JUNTAS):
        a, alpha, d = DH[i]
        T = T @ matriz_dh(a, alpha, d, q[i])
        out.append(T)
    return out


def fkine(q):
    """T(q) = A_1(q1) · ... · A_7(q7): pose 4x4 da flange na base."""
    return frames(q)[-1]


def pontos_juntas(q):
    """Origens dos frames DH (8x3), para desenhar o robô como 'palito'.

    Como a_i = 0, várias origens coincidem: {1} e {2} no ombro, {3} e {4} no
    cotovelo, {5} e {6} no centro do punho.
    """
    return np.array([T[:3, 3] for T in frames(q)])
