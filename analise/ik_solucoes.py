"""Parte B — múltiplas soluções da IK para UMA pose (acima da vaga do palete).

O iiwa tem 7 juntas: além dos ramos discretos (sinais de q2, q4, q6, o
"Status" da KUKA, até 8 combinações), cada ramo tem infinitas soluções (o
cotovelo gira em torno da reta ombro–punho). O código escolhe o ramo pedido e,
dentro dele, a solução mais perto da configuração de referência.

Uso:  python -m analise.ik_solucoes [--viewer]   (no viewer, troca de solução a cada 3 s)
"""
import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cinematica.fk import fkine, pontos_juntas
from cinematica.ik import todas_as_solucoes
from cinematica.lie import angulo_entre
from cinematica.modelo import Q_HOME, R_PARA_BAIXO
from util import FIGURAS, salvar_md, tabela_md

ALVO = [0.27, -0.53, 0.40]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true")
    args = ap.parse_args()
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R_PARA_BAIXO, ALVO
    sols = todas_as_solucoes(T, q_ref=Q_HOME)

    linhas = []
    fig = plt.figure(figsize=(14, 7))
    for k, (ramo, q) in enumerate(sols.items()):
        Tq = fkine(q)
        ep = 1000 * np.linalg.norm(Tq[:3, 3] - T[:3, 3])
        eo = np.degrees(angulo_entre(Tq[:3, :3], T[:3, :3]))
        dist = np.degrees(np.linalg.norm(q - Q_HOME))
        linhas.append([str(ramo), " ".join(f"{x:.0f}" for x in np.degrees(q)), f"{ep:.1e}", f"{eo:.1e}", f"{dist:.0f}"])
        ax = fig.add_subplot(2, 4, k + 1, projection="3d")
        P = pontos_juntas(q)
        ax.plot(P[:, 0], P[:, 1], P[:, 2], "-o", color="#257de0", ms=3, lw=2)
        ax.plot(*np.array(ALVO)[:, None], "x", color="#ec4647", ms=8)
        ax.set_title(f"(s2, s4, s6) = {ramo}", fontsize=9)
        ax.set_xlim(-0.6, 0.6); ax.set_ylim(-0.8, 0.4); ax.set_zlim(0, 1.0)
        ax.view_init(elev=20, azim=-60)
        ax.set_xticklabels([]); ax.set_yticklabels([]); ax.set_zticklabels([])
    fig.suptitle(f"Mesma pose da ferramenta (x vermelho = {ALVO}, apontando para baixo): "
                 f"{len(sols)} ramos encontrados", x=0.02, ha="left")
    fig.tight_layout()
    fig.savefig(FIGURAS / "parteB_solucoes_ik.png", dpi=130)
    plt.close(fig)

    escolhida = min(sols.items(), key=lambda kv: np.linalg.norm(kv[1] - Q_HOME))
    texto = ("### Parte B — múltiplas soluções para a pose acima da vaga do palete\n\n"
             + tabela_md(["ramo (sinais q2, q4, q6)", "q (°)", "erro pos. (mm)", "erro ori. (°)",
                          "‖q − q_home‖ (°)"], linhas)
             + f"\nNote que |q4| é igual em todos os ramos: a distância ombro–punho só depende de q4. "
             + f"Sem ramo pedido, o código fica com a solução mais próxima do repouso: {escolhida[0]}.\n")
    print(texto)
    salvar_md("parteB_solucoes.md", texto)

    if args.viewer:
        import time
        from simulacao.sim import Simulacao
        sim = Simulacao(viewer=True)
        sim.alvo(np.array(ALVO))
        while sim.aberto():
            for ramo, q in sols.items():
                print("ramo", ramo, "q (°) =", np.round(np.degrees(q)).tolist())
                sim.definir_q(q)
                t0 = time.time()
                while time.time() - t0 < 3 and sim.aberto():
                    sim.viewer.sync()
                    time.sleep(0.05)
                if not sim.aberto():
                    break


if __name__ == "__main__":
    main()
