"""Parte C.3 — mapa de manipulabilidade w(q2, q4) e elipsoides de velocidade.

Mapa: q2 e q4 variam (ombro e cotovelo, as juntas que mais mudam o alcance);
as demais ficam fixas em q1 = q3 = q5 = q7 = 0 e q6 = 0. Com q6 = 0, a reta
q2 = 0 também é singular (família interna q2 = q6 = 0), então o mapa mostra
as duas: q4 = 0 (fronteira) e q2 = 0 (interna).

Elipsoides: {ṗ = Jv q̇ : ‖q̇‖ ≤ 1 rad/s} em três configurações do mesmo braço,
mudando só o cotovelo: bem condicionada, intermediária e quase singular.

Uso:  python -m analise.mapa_w
"""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cinematica.fk import pontos_juntas
from cinematica.manipulabilidade import elipsoide_velocidade, medidas_q
from util import FIGURAS, salvar_md, tabela_md

FIXAS = np.zeros(7)
ELIPSOIDES = [("bem condicionada", np.radians([0, 30, 0, -90, 0, 60, 0])),
              ("intermediária", np.radians([0, 30, 0, -30, 0, 60, 0])),
              ("quase singular", np.radians([0, 30, 0, -4, 0, 60, 0]))]


def mapa():
    q2 = np.radians(np.linspace(-120, 120, 121))
    q4 = np.radians(np.linspace(-120, 120, 121))
    W = np.zeros((len(q4), len(q2)))
    for i, a4 in enumerate(q4):
        for j, a2 in enumerate(q2):
            q = FIXAS.copy()
            q[1], q[3] = a2, a4
            W[i, j] = medidas_q(q)["w"]
    fig, ax = plt.subplots(figsize=(7.5, 6))
    im = ax.pcolormesh(np.degrees(q2), np.degrees(q4), W, cmap="Blues", shading="auto")
    fig.colorbar(im, ax=ax, label="w = √det(J Jᵀ)")
    ax.axhline(0, color="#ec4647", lw=2)
    ax.axvline(0, color="#f47230", lw=2, ls="--")
    ax.text(-115, 4, "q4 = 0: singularidade de FRONTEIRA (cotovelo esticado)", color="#9b1c1c", fontsize=9)
    ax.text(3, -115, "q2 = 0 (com q6 = 0):\nsingularidade INTERNA", color="#8a3b08", fontsize=9)
    ax.set_xlabel("q2 (°)")
    ax.set_ylabel("q4 (°)")
    ax.set_title("Manipulabilidade w(q2, q4), com q1 = q3 = q5 = q6 = q7 = 0", loc="left", fontsize=10)
    for nome, q in ELIPSOIDES:
        ax.plot(np.degrees(q[1]), np.degrees(q[3]), "o", ms=7, mfc="white", mec="#3a3a3a")
        ax.annotate(nome, (np.degrees(q[1]), np.degrees(q[3])), xytext=(6, 4), textcoords="offset points",
                    fontsize=8, color="#3a3a3a")
    fig.tight_layout()
    fig.savefig(FIGURAS / "parteC_mapa_w.png", dpi=140)
    plt.close(fig)
    i, j = np.unravel_index(np.argmax(W), W.shape)
    return W.max(), np.degrees(q2[j]), np.degrees(q4[i])


def elipsoides():
    fig = plt.figure(figsize=(14, 5))
    linhas = []
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 30), np.linspace(0, np.pi, 15))
    esfera = np.stack([np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v)])
    for k, (nome, q) in enumerate(ELIPSOIDES):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        P = pontos_juntas(q)
        ax.plot(P[:, 0], P[:, 1], P[:, 2], "-o", color="#3a3a3a", ms=3, lw=2)
        c, eixos, s = elipsoide_velocidade(q)
        esc = 0.5  # 1 rad/s -> desenho em escala 0,5
        E = (eixos * esc) @ esfera.reshape(3, -1)
        ax.plot_wireframe(c[0] + E[0].reshape(u.shape), c[1] + E[1].reshape(u.shape), c[2] + E[2].reshape(u.shape),
                          color="#257de0", lw=0.5)
        m = medidas_q(q)
        ax.set_title(f"{nome}: q4 = {np.degrees(q[3]):.0f}°\nσ(Jv) = {np.round(s, 3).tolist()} m/s", fontsize=9)
        ax.set_xlim(-0.2, 1.0); ax.set_ylim(-0.6, 0.6); ax.set_zlim(0, 1.2)
        ax.set_box_aspect((1.2, 1.2, 1.2))
        ax.view_init(elev=15, azim=-70)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
        linhas.append([nome, f"{np.degrees(q[3]):.0f}", " / ".join(f"{x:.3f}" for x in s),
                       f"{m['w']:.4f}", f"{m['sigma_min']:.4f}", f"{m['kappa']:.1f}"])
    fig.suptitle("Elipsoide de velocidade linear da flange (‖q̇‖ ≤ 1 rad/s, desenhado na escala 0,5)",
                 x=0.02, ha="left", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(FIGURAS / "parteC_elipsoides.png", dpi=140)
    plt.close(fig)
    return linhas


def main():
    wmax, a2, a4 = mapa()
    linhas = elipsoides()
    texto = ("### Parte C.3 — manipulabilidade\n\n"
             + f"Mapa w(q2, q4): máximo w = {wmax:.3f} em q2 = {a2:.0f}°, q4 = {a4:.0f}° "
             + "(figura parteC_mapa_w.png).\n\n"
             + tabela_md(["configuração", "q4 (°)", "semi-eixos do elipsoide linear (m/s)", "w (6×7)",
                          "σ_min (6×7)", "κ (6×7)"], linhas))
    print(texto)
    salvar_md("parteC_manipulabilidade.md", texto)


if __name__ == "__main__":
    main()
