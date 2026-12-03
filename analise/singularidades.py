"""Parte C.2 — singularidades do iiwa.

Como foram achadas:
1. Busca numérica: minimizar σ_min(J(q)) a partir de 150 sementes aleatórias,
   respeitando os limites. Todas as soluções caíram em 4 famílias.
2. Cada família é então conferida aqui em 200 configurações aleatórias que
   satisfazem a condição: posto(J) = 5 em todas.

Famílias (posto 5, ou seja, a ferramenta perde UMA direção de movimento):
- q4 = 0 ............ FRONTEIRA: cotovelo esticado, punho a 0,82 m do ombro.
                      Direção perdida: a radial ombro→punho (não dá para
                      afastar o punho do ombro).
- q2 = 0 e q6 = 0 ... INTERNA: J1 alinha com J3 e J5 alinha com J7. Cada par
                      alinhado vale por uma junta só; a redundância compensa
                      um alinhamento, mas não os dois.
- q2 = 0 e q3 = ±90°  INTERNA (ombro alinhado + braço girado de lado).
- q6 = 0 e q5 = ±90°  INTERNA (punho alinhado + antebraço girado de lado).

Uso:  python -m analise.singularidades [--viewer]
"""
import argparse

import numpy as np

from cinematica.fk import fkine
from cinematica.jacobiana import jacobiana
from cinematica.modelo import D_PUNHO_FLANGE, OMBRO, Q_MAX, Q_MIN
from util import salvar_md, tabela_md

FAMILIAS = [
    ("q4 = 0", "fronteira", {3: 0.0}),
    ("q2 = 0 e q6 = 0", "interna", {1: 0.0, 5: 0.0}),
    ("q2 = 0 e q3 = +90°", "interna", {1: 0.0, 2: np.pi / 2}),
    ("q6 = 0 e q5 = +90°", "interna", {5: 0.0, 4: np.pi / 2}),
]
# Exemplo mostrado no simulador: braço estendido à frente, cotovelo esticado
Q_FRONTEIRA = np.radians([0, 60, 0, 0, 0, 60, 0])


def verificar(rng, n=200):
    linhas = []
    for nome, tipo, fixos in FAMILIAS:
        postos, smins = [], []
        for _ in range(n):
            q = rng.uniform(0.9 * Q_MIN, 0.9 * Q_MAX)
            for k, v in fixos.items():
                q[k] = v
            s = np.linalg.svd(jacobiana(q), compute_uv=False)
            postos.append(int(np.sum(s > 1e-9)))
            smins.append(s[-1])
        linhas.append([nome, tipo, n, f"{min(postos)}–{max(postos)}", f"{max(smins):.1e}"])
    q = rng.uniform(0.9 * Q_MIN, 0.9 * Q_MAX)
    s = np.linalg.svd(jacobiana(q), compute_uv=False)
    linhas.append(["genérica (para comparação)", "—", 1, str(int(np.sum(s > 1e-9))), f"{s[-1]:.2f}"])
    return linhas


def direcao_perdida(q):
    """u_min: direção da tarefa [v; ω] que J não consegue gerar em q."""
    U, s, _ = np.linalg.svd(jacobiana(q))
    return U[:, -1], s[-1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true", help="mostra a singularidade de fronteira no MuJoCo")
    args = ap.parse_args()
    rng = np.random.default_rng(3)
    linhas = verificar(rng)

    u, smin = direcao_perdida(Q_FRONTEIRA)
    T = fkine(Q_FRONTEIRA)
    punho = T[:3, 3] - D_PUNHO_FLANGE * T[:3, 2]
    radial = (punho - OMBRO) / np.linalg.norm(punho - OMBRO)
    # a direção perdida combina translação radial com uma rotação que mantém o punho no lugar;
    # comparamos a parte linear com a radial
    v = u[:3] / np.linalg.norm(u[:3])
    ang = np.degrees(np.arccos(min(1.0, abs(v @ radial))))

    texto = ("### Parte C.2 — singularidades\n\n"
             + tabela_md(["família", "tipo", "amostras", "posto de J", "maior σ_min"], linhas)
             + f"\nExemplo de fronteira mostrado no simulador: q = {np.degrees(Q_FRONTEIRA).round(0).tolist()}°, "
             + f"σ_min = {smin:.1e}. Direção perdida u_min = [v; ω] = {np.round(u, 3).tolist()}. "
             + f"A parte linear faz {ang:.1f}° com a reta ombro→punho: é a direção radial, "
             + "a ferramenta não consegue se afastar do ombro.\n")
    print(texto)
    salvar_md("parteC_singularidades.md", texto)

    if args.viewer:
        mostrar(Q_FRONTEIRA, punho, radial)


def mostrar(q, punho, radial):
    """Robô parado na singularidade de fronteira, com uma seta na direção perdida."""
    import time

    import mujoco

    from simulacao.sim import Simulacao
    sim = Simulacao(viewer=True)
    sim.definir_q(q)
    p_ferr = sim.pose()[0]
    try:
        with sim.viewer.lock():
            g = sim.viewer.user_scn.geoms[0]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3),
                                np.zeros(9), np.array([0.9, 0.1, 0.1, 1.0], dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.012, p_ferr, p_ferr + 0.25 * radial)
            sim.viewer.user_scn.ngeom = 1
    except Exception as e:  # versão do MuJoCo sem mjv_connector: só não desenha a seta
        print("(não foi possível desenhar a seta:", e, ")")
    print("Cotovelo esticado (q4 = 0). Seta vermelha: direção que a ferramenta NÃO consegue seguir.")
    print("Feche a janela para sair.")
    sim.sincronizar(forcar=True)
    while sim.aberto():
        sim.viewer.sync()
        time.sleep(0.05)


if __name__ == "__main__":
    main()
