"""Parte A — fkine(q) × pose da flange lida no MuJoCo.

20 configurações: repouso, cada junta no limite mínimo e no máximo (as outras
no repouso) e 5 aleatórias. Só cinemática: mj_forward, sem avançar o tempo.
Erro de orientação = ângulo da rotação R_calcᵀ R_sim.

Uso:  python -m testes.test_fk_simulador
"""
import sys

import numpy as np

from cinematica.fk import fkine
from cinematica.lie import angulo_entre
from cinematica.modelo import Q_HOME, Q_MAX, Q_MIN
from simulacao.sim import Simulacao
from util import salvar_md, tabela_md

TOL_MM, TOL_GRAUS = 1.0, 0.5


def configuracoes():
    cfg = [("repouso (home)", Q_HOME.copy())]
    for i in range(7):
        for nome, lim in (("mín", Q_MIN), ("máx", Q_MAX)):
            q = Q_HOME.copy()
            q[i] = lim[i]
            cfg.append((f"J{i + 1} no {nome} ({np.degrees(lim[i]):+.0f}°)", q))
    rng = np.random.default_rng(2026)
    for k in range(5):
        cfg.append((f"aleatória {k + 1}", rng.uniform(Q_MIN, Q_MAX)))
    return cfg


def main():
    sim = Simulacao()
    linhas, pior = [], (0.0, 0.0)
    for nome, q in configuracoes():
        sim.definir_q(q)
        T_sim = sim.T()
        T_calc = fkine(q)
        e_p = 1000 * np.linalg.norm(T_calc[:3, 3] - T_sim[:3, 3])
        e_o = np.degrees(angulo_entre(T_calc[:3, :3], T_sim[:3, :3]))
        pior = (max(pior[0], e_p), max(pior[1], e_o))
        p = T_sim[:3, 3]
        linhas.append([nome, " ".join(f"{np.degrees(x):.0f}" for x in q),
                       f"({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})", f"{e_p:.2e}", f"{e_o:.2e}"])
    ok = pior[0] < TOL_MM and pior[1] < TOL_GRAUS
    texto = ("### Parte A — fkine × simulador\n\n"
             + tabela_md(["configuração", "q (°)", "p no simulador (m)", "erro de posição (mm)",
                          "erro de orientação (°)"], linhas)
             + f"\nPior caso: {pior[0]:.2e} mm e {pior[1]:.2e}°. "
             + f"Critério (< {TOL_MM} mm e < {TOL_GRAUS}°): {'ATENDIDO' if ok else 'NÃO atendido'}.\n")
    print(texto)
    salvar_md("parteA_fk.md", texto)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
