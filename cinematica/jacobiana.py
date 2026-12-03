"""Jacobiana geométrica do iiwa a partir dos frames DH.

Convenção adotada (declarada no relatório):
- J(q) é 6x7, com linhas [v; ω] (velocidade LINEAR primeiro, depois angular);
- referencial: a BASE do robô (frame {0});
- ponto de referência: a flange (origem do frame {7} = site "attachment_site").
Assim  [ṗ; ω] = J(q) q̇. É a mesma convenção de mj_jacSite.

Para junta de revolução i (Siciliano et al., eq. 3.30), com z_{i-1} e o_{i-1}
o eixo z e a origem do frame {i-1} escritos na base:
    J_v,i = z_{i-1} × (p_e − o_{i-1})
    J_ω,i = z_{i-1}
"""
import numpy as np

from .fk import frames
from .modelo import N_JUNTAS


def jacobiana(q):
    """J(q) 6x7 = [Jv; Jω], na base, no ponto da flange."""
    Ts = frames(q)
    p_e = Ts[-1][:3, 3]
    J = np.zeros((6, N_JUNTAS))
    for i in range(N_JUNTAS):
        z, o = Ts[i][:3, 2], Ts[i][:3, 3]
        J[:3, i] = np.cross(z, p_e - o)
        J[3:, i] = z
    return J
