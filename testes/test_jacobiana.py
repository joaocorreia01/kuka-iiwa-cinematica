"""Parte C.1 — jacobiana × diferenças finitas de fkine (e × mj_jacSite do MuJoCo).

Coluna i por diferença central:
  linear:  (p(q + h e_i) − p(q − h e_i)) / 2h
  angular: log(R(q + h e_i) · R(q − h e_i)ᵀ) / 2h   (vetor de rotação, na base)

Uso:  python -m testes.test_jacobiana
"""
import sys

import numpy as np

from cinematica.fk import fkine
from cinematica.jacobiana import jacobiana
from cinematica.lie import log_so3
from cinematica.modelo import Q_MAX, Q_MIN
from util import salvar_md, tabela_md

H = 1e-6


def jacobiana_numerica(q):
    Jn = np.zeros((6, 7))
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = H
        Tp, Tm = fkine(q + dq), fkine(q - dq)
        Jn[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * H)
        Jn[3:, i] = log_so3(Tp[:3, :3] @ Tm[:3, :3].T) / (2 * H)
    return Jn


def main():
    rng = np.random.default_rng(11)
    qs = [np.zeros(7), np.radians([0, 45, 0, -90, 0, 0, 0])] + [rng.uniform(Q_MIN, Q_MAX) for _ in range(48)]
    erros_fd = [np.max(np.abs(jacobiana(q) - jacobiana_numerica(q))) for q in qs]

    try:
        from simulacao.sim import Simulacao
        sim = Simulacao()
        erros_mj = []
        for q in qs:
            sim.definir_q(q)
            erros_mj.append(np.max(np.abs(jacobiana(q) - sim.jacobiana_simulador())))
        linha_mj = ["jacobiana do MuJoCo (mj_jacSite)", len(qs), f"{max(erros_mj):.2e}", f"{np.mean(erros_mj):.2e}"]
    except ImportError:
        linha_mj = ["jacobiana do MuJoCo (mj_jacSite)", "-", "MuJoCo não instalado", "-"]

    texto = ("### Parte C.1 — jacobiana geométrica (6×7, base, ponto = flange, linhas [v; ω])\n\n"
             + tabela_md(["referência", "configurações", "max |J − J_ref|", "média do máx."],
                         [["diferenças finitas centrais de fkine (h = 1e-6 rad)", len(qs),
                           f"{max(erros_fd):.2e}", f"{np.mean(erros_fd):.2e}"], linha_mj]))
    print(texto)
    salvar_md("parteC_jacobiana.md", texto)
    return 0 if max(erros_fd) < 1e-6 else 1


if __name__ == "__main__":
    sys.exit(main())
