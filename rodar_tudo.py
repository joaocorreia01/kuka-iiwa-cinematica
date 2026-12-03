"""Roda todas as partes sem abrir janelas e gera figuras/ e RELATORIO.md.

Uso (na raiz do repositório):  python rodar_tudo.py
Leva alguns minutos (o teste de ida e volta da IK é o mais demorado).
"""
import csv
import subprocess
import sys
import time

import numpy as np

from util import FIGURAS, RAIZ, tabela_md

PASSOS = [
    ("Parte A · fkine × simulador", ["-m", "testes.test_fk_simulador"]),
    ("Parte B · ida e volta da IK", ["-m", "testes.test_ik_ida_volta", "200"]),
    ("Parte B · múltiplas soluções", ["-m", "analise.ik_solucoes"]),
    ("Parte C · jacobiana", ["-m", "testes.test_jacobiana"]),
    ("Parte C · singularidades", ["-m", "analise.singularidades"]),
    ("Parte C · manipulabilidade", ["-m", "analise.mapa_w"]),
    ("Cenário 1", ["-m", "cenarios.cenario1_reta"]),
    ("Cenário 2", ["-m", "cenarios.cenario2_singularidade"]),
    ("Cenário 3", ["-m", "cenarios.cenario3_paletizacao"]),
]


def resumo_csv(nome):
    with open(FIGURAS / f"{nome}.csv") as f:
        r = list(csv.DictReader(f))
    col = lambda k: np.array([float(x[k]) for x in r])
    t = col("t")
    dt = t[1] - t[0]
    ep = np.sqrt(col("e_px") ** 2 + col("e_py") ** 2 + col("e_pz") ** 2)
    eo = np.sqrt(col("e_ox") ** 2 + col("e_oy") ** 2 + col("e_oz") ** 2)
    qd_bruto = np.max([np.abs(col(f"qd_bruto{i}")) for i in range(1, 8)])
    qd_med = np.max([np.abs(col(f"qd{i}")) for i in range(1, 8)])
    return [nome, f"{1000 * ep.max():.2f}", f"{1000 * np.sqrt(np.mean(ep ** 2)):.2f}", f"{np.degrees(eo.max()):.3f}",
            f"{np.degrees(qd_bruto):.0f}", f"{np.degrees(qd_med):.0f}", f"{col('sigma_min').min():.4f}",
            f"{np.sum(col('escala_vel') > 1) * dt:.2f}", "sim" if col("trava_pos").max() > 0 else "não"]


def main():
    status = []
    for nome, cmd in PASSOS:
        t0 = time.time()
        print(f"\n===== {nome} =====", flush=True)
        r = subprocess.run([sys.executable] + cmd, cwd=RAIZ)
        status.append([nome, "ok" if r.returncode == 0 else f"código {r.returncode}", f"{time.time() - t0:.0f} s"])

    import mujoco
    partes = {n: (FIGURAS / n).read_text(encoding="utf-8") if (FIGURAS / n).exists() else "_(não gerado)_\n"
              for n in ("parteA_fk.md", "parteB_ik.md", "parteB_solucoes.md", "parteC_jacobiana.md",
                        "parteC_singularidades.md", "parteC_manipulabilidade.md")}
    cenarios = tabela_md(["execução", "erro pos. máx. (mm)", "erro pos. RMS (mm)", "erro ori. máx. (°)",
                          "pico q̇ comandado (°/s)", "pico q̇ medido (°/s)", "σ_min mínimo",
                          "tempo em saturação (s)", "junta travada no limite?"],
                         [resumo_csv(n) for n in ("cenario1_reta", "cenario2_pinv", "cenario2_dls",
                                                  "cenario3_sem_nulo", "cenario3_com_nulo")])
    modelo = (RAIZ / "RELATORIO_modelo.md").read_text(encoding="utf-8")
    texto = (modelo.replace("{{VERSAO_MUJOCO}}", mujoco.__version__)
             .replace("{{DATA}}", time.strftime("%d/%m/%Y %H:%M"))
             .replace("{{PARTE_A}}", partes["parteA_fk.md"])
             .replace("{{PARTE_B}}", partes["parteB_ik.md"])
             .replace("{{PARTE_B_SOLUCOES}}", partes["parteB_solucoes.md"])
             .replace("{{PARTE_C_J}}", partes["parteC_jacobiana.md"])
             .replace("{{PARTE_C_SING}}", partes["parteC_singularidades.md"])
             .replace("{{PARTE_C_W}}", partes["parteC_manipulabilidade.md"])
             .replace("{{CENARIOS}}", cenarios))
    (RAIZ / "RELATORIO.md").write_text(texto, encoding="utf-8")
    print("\n" + tabela_md(["passo", "resultado", "tempo"], status))
    print("Relatório: RELATORIO.md · figuras e CSV: figuras/")


if __name__ == "__main__":
    main()
