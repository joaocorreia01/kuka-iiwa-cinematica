"""Referências no espaço da ferramenta: x_d(t) e ẋ_d(t)."""
import numpy as np

from cinematica.lie import Rz
from cinematica.modelo import R_PARA_BAIXO


def trapezio(L, v_max, a_max):
    """Perfil trapezoidal de velocidade para percorrer L metros.

    Devolve (s(t), ṡ(t), T): posição e velocidade ao longo do caminho e a
    duração. Se L for curto demais para atingir v_max, vira triângulo.
    """
    t_a = v_max / a_max
    if a_max * t_a ** 2 > L:              # triângulo
        t_a = np.sqrt(L / a_max)
        v_max = a_max * t_a
    T = 2 * t_a + (L - a_max * t_a ** 2) / v_max

    def s(t):
        t = np.clip(t, 0, T)
        if t < t_a:
            return 0.5 * a_max * t ** 2, a_max * t
        if t < T - t_a:
            return 0.5 * a_max * t_a ** 2 + v_max * (t - t_a), v_max
        r = T - t
        return L - 0.5 * a_max * r ** 2, a_max * r

    return s, T


def quintica(T):
    """s(τ) = 10τ³ − 15τ⁴ + 6τ⁵: velocidade e aceleração nulas nas pontas."""
    def s(t):
        tau = np.clip(t / T, 0, 1)
        return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5, (30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4) / T
    return s


class Reta:
    """Reta p0 -> p1 com perfil trapezoidal; orientação constante R."""

    def __init__(self, p0, p1, v_max, a_max, R=R_PARA_BAIXO, t_inicio=0.0):
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        L = np.linalg.norm(self.p1 - self.p0)
        self.u = (self.p1 - self.p0) / L
        self.s, self.duracao = trapezio(L, v_max, a_max)
        self.R, self.t0 = R, t_inicio

    def __call__(self, t):
        s, sd = self.s(t - self.t0)
        return self.p0 + s * self.u, self.R, sd * self.u, np.zeros(3)


class IdaEVolta:
    """Vai por uma Reta, espera, e volta pelo mesmo caminho."""

    def __init__(self, p0, p1, v_max, a_max, pausa=0.5, R=R_PARA_BAIXO):
        self.ida = Reta(p0, p1, v_max, a_max, R)
        self.volta = Reta(p1, p0, v_max, a_max, R, t_inicio=self.ida.duracao + pausa)
        self.duracao = 2 * self.ida.duracao + pausa

    def __call__(self, t):
        return self.ida(t) if t < self.volta.t0 else self.volta(t)


class ArcoEmTornoDaBase:
    """Arco em torno do eixo de J1, da esteira até o palete.

    Ângulo θ, raio r e altura z interpolados pela quíntica; a ferramenta aponta
    para baixo e gira junto com θ (R_d = Rz(θ − θ0 + ψ0)·R_para_baixo), como numa
    paletização em que a caixa acompanha o giro da base.
    """

    def __init__(self, p0, p1, duracao, psi0=0.0):
        self.duracao, self.psi0 = duracao, psi0
        self.s = quintica(duracao)
        self.th0, self.th1 = np.arctan2(p0[1], p0[0]), np.arctan2(p1[1], p1[0])
        self.r0, self.r1 = np.hypot(p0[0], p0[1]), np.hypot(p1[0], p1[1])
        self.z0, self.z1 = p0[2], p1[2]

    def __call__(self, t):
        s, sd = self.s(t)
        th = self.th0 + s * (self.th1 - self.th0)
        r = self.r0 + s * (self.r1 - self.r0)
        z = self.z0 + s * (self.z1 - self.z0)
        thd, rd, zd = sd * (self.th1 - self.th0), sd * (self.r1 - self.r0), sd * (self.z1 - self.z0)
        c, sn = np.cos(th), np.sin(th)
        p = np.array([r * c, r * sn, z])
        v = np.array([rd * c - r * sn * thd, rd * sn + r * c * thd, zd])
        R = Rz(th - self.th0 + self.psi0) @ R_PARA_BAIXO
        return p, R, v, np.array([0.0, 0.0, thd])
