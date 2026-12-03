"""Figuras dos cenários: eixo de tempo compartilhado, painéis empilhados.

De cima para baixo: (1) juntas, (2) efetuador, (3) manipulabilidade.
Todos os dados vêm do que foi MEDIDO no simulador (ver executar.py).
"""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cinematica.modelo import Q_MAX, QD_MAX, QD_MAX_GRAUS
from .executar import FIGURAS

CORES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TEXTO = "#3a3a3a"
GRADE = "#e4e4e4"
plt.rcParams.update({
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9, "axes.edgecolor": "#9c9c9c",
    "axes.grid": True, "grid.color": GRADE, "grid.linewidth": 0.6, "lines.linewidth": 1.4,
    "legend.fontsize": 8, "legend.frameon": False, "axes.spines.top": False, "axes.spines.right": False,
})


def _instantes_criticos(d):
    ev = []
    i = int(np.argmin(d["sigma_min"]))
    ev.append((d["t"][i], f"σ_min mínimo ({d['sigma_min'][i]:.3f})", "#6a4ce2"))
    sat = np.flatnonzero(d["escala"] > 1.0)
    if sat.size:
        ev.append((d["t"][sat[0]], "limite de velocidade atingido", "#ec4647"))
    trv = np.flatnonzero(d["trava"])
    if trv.size:
        ev.append((d["t"][trv[0]], "junta parada no limite de posição", "#f2a600"))
    return ev


def figura_tres_paineis(d, titulo, nome, mostrar=False):
    t = d["t"]
    fig, ax = plt.subplots(8, 1, figsize=(11.5, 17), sharex=True,
                           gridspec_kw={"height_ratios": [1.3, 1.3, 1.2, 0.9, 0.9, 0.9, 0.9, 0.9]})
    fig.suptitle(titulo, fontsize=12, color=TEXTO, x=0.06, ha="left")

    # ---------- 1. JUNTAS
    for i in range(7):
        ax[0].plot(t, np.degrees(d["q"][:, i]), color=CORES[i], label=f"J{i + 1}")
    for lim, txt in ((120, "limite J2, J4, J6 (±120°)"), (170, "limite J1, J3, J5 (±170°; J7 ±175°)")):
        for s in (1, -1):
            ax[0].axhline(s * lim, color="#7a7a7a", ls="--", lw=0.9, label=txt if s == 1 else None)
    ax[0].set_ylabel("q (°)")
    ax[0].set_title("1 · Juntas: posição medida", loc="left")
    ax[0].legend(ncol=1, loc="upper left", bbox_to_anchor=(1.005, 1.0))

    for i in range(7):
        ax[1].plot(t, 100 * d["qd"][:, i] / QD_MAX[i], color=CORES[i])
    for s in (1, -1):
        ax[1].axhline(100 * s, color="#7a7a7a", ls="--", lw=0.9)
    ax[1].text(t[-1], 100, " limite (catálogo)", va="bottom", ha="right", color=TEXTO, fontsize=8)
    ax[1].set_ylabel("q̇ / q̇_max (%)")
    ax[1].set_title("Juntas: velocidade medida, em % do limite de cada junta "
                    f"({', '.join(f'{v:.0f}' for v in QD_MAX_GRAUS)} °/s)", loc="left")

    # ---------- 2. EFETUADOR
    for k, eixo in enumerate("xyz"):
        ax[2].plot(t, d["p"][:, k], color=CORES[k], label=f"{eixo} realizada")
        ax[2].plot(t, d["p_d"][:, k], color=CORES[k], ls="--", lw=1.0, label=f"{eixo} desejada")
    ax[2].set_ylabel("posição (m)")
    ax[2].set_title("2 · Efetuador: posição desejada (tracejado) × realizada (contínuo)", loc="left")
    ax[2].legend(ncol=3, loc="best")

    ax[3].plot(t, np.linalg.norm(d["v_d"], axis=1), color="#7a7a7a", ls="--", label="‖v‖ desejada")
    ax[3].plot(t, np.linalg.norm(d["v"], axis=1), color=CORES[0], label="‖v‖ realizada")
    ax[3].set_ylabel("‖v‖ (m/s)")
    ax[3].set_title("Efetuador: rapidez da ferramenta", loc="left")
    ax[3].legend(loc="best")

    ax[4].plot(t, 1000 * np.linalg.norm(d["e"][:, :3], axis=1), color=CORES[1])
    ax[4].set_ylabel("‖e_p‖ (mm)")
    ax[4].set_title("Efetuador: erro de rastreamento de posição", loc="left")
    ax[5].plot(t, np.degrees(np.linalg.norm(d["e"][:, 3:], axis=1)), color=CORES[2])
    ax[5].set_ylabel("‖e_o‖ (°)")
    ax[5].set_title("Efetuador: erro de orientação", loc="left")

    # ---------- 3. MANIPULABILIDADE
    ax[6].plot(t, d["w"], color=CORES[6])
    ax[6].set_ylabel("w")
    ax[6].set_title("3 · Manipulabilidade w = √det(J Jᵀ)", loc="left")
    ax[7].plot(t, d["sigma_min"], color=CORES[6])
    ax[7].set_ylabel("σ_min")
    ax[7].set_title("Menor valor singular de J", loc="left")
    ax[7].set_xlabel("tempo (s)")

    for k, (tc, txt, cor) in enumerate(_instantes_criticos(d)):
        for a in ax:
            a.axvline(tc, color=cor, lw=1.2, ls=":")
        ax[-1].annotate(txt, (tc, 0), xycoords=("data", "axes fraction"), xytext=(4, 6 + 14 * k),
                        textcoords="offset points", color=cor, fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    caminho = FIGURAS / f"{nome}.png"
    fig.savefig(caminho, dpi=130)
    if mostrar:
        import subprocess, sys
        subprocess.Popen(["xdg-open" if sys.platform.startswith("linux") else "open", str(caminho)])
    plt.close(fig)
    return caminho


def figura_comparacao(runs, titulo, nome, mostrar=False):
    """Duas execuções no mesmo gráfico (pinv × DLS, ou sem × com espaço nulo)."""
    fig, ax = plt.subplots(6, 1, figsize=(10, 14), sharex=True)
    fig.suptitle(titulo, fontsize=12, color=TEXTO, x=0.06, ha="left")
    for k, d in enumerate(runs):
        cor, t = CORES[k], d["t"]
        r = d["rotulo"]
        ax[0].plot(t, 100 * np.max(np.abs(d["qd_bruto"]) / QD_MAX, axis=1), color=cor, ls="--", lw=1.0,
                   label=f"{r}: comandado pelo controlador (antes do limite)")
        ax[0].plot(t, 100 * np.max(np.abs(d["qd"]) / QD_MAX, axis=1), color=cor, label=f"{r}: medido")
        ax[1].plot(t, 1000 * np.linalg.norm(d["e"][:, :3], axis=1), color=cor, label=r)
        ax[2].plot(t, np.linalg.norm(d["v"], axis=1), color=cor, label=f"{r}: realizada")
        ax[3].plot(t, d["w"], color=cor, label=r)
        ax[4].plot(t, d["sigma_min"], color=cor, label=r)
        ax[5].plot(t, 100 * np.max(np.abs(d["q"]) / Q_MAX, axis=1), color=cor, label=r)
        if k == 0:
            ax[2].plot(t, np.linalg.norm(d["v_d"], axis=1), color="#7a7a7a", ls="--", label="desejada")
    ax[0].axhline(100, color="#7a7a7a", ls="--", lw=0.9)
    ax[0].set_yscale("symlog", linthresh=100)
    ax[0].set_ylim(bottom=0)
    ax[0].set_ylabel("max_i |q̇_i|/q̇_max,i (%)")
    ax[0].set_title("Pico de velocidade de junta (escala log acima de 100%)", loc="left")
    ax[1].set_ylabel("‖e_p‖ (mm)")
    ax[1].set_title("Erro de rastreamento de posição", loc="left")
    ax[2].set_ylabel("‖v‖ (m/s)")
    ax[2].set_title("Rapidez da ferramenta", loc="left")
    ax[3].set_ylabel("w")
    ax[3].set_title("Manipulabilidade w(t)", loc="left")
    ax[4].set_ylabel("σ_min")
    ax[4].set_title("Menor valor singular σ_min(t)", loc="left")
    ax[5].axhline(100, color="#7a7a7a", ls="--", lw=0.9)
    ax[5].set_ylabel("max_i |q_i|/q_max,i (%)")
    ax[5].set_title("Junta mais perto do limite de posição (100% = no limite)", loc="left")
    ax[5].set_xlabel("tempo (s)")
    for a in ax:
        a.legend(loc="best")
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    caminho = FIGURAS / f"{nome}.png"
    fig.savefig(caminho, dpi=130)
    plt.close(fig)
    return caminho
