"""Parte B — teste de ida e volta da IK e casos de erro.

Sorteia N configurações dentro dos limites, calcula T_i = fkine(q_i) e
verifica fkine(ikine(T_i)) ≈ T_i. Duas variantes:
  - livre:  semente no repouso, qualquer ramo;
  - ramo:   pedindo o mesmo ramo (sinais de q2, q4, q6) de q_i.
Também confere que poses impossíveis geram erro explícito.

Uso:  python -m testes.test_ik_ida_volta [N]
"""
import sys
import time

import numpy as np

from cinematica.fk import fkine
from cinematica.ik import IKErro, ikine, ramo_de
from cinematica.lie import angulo_entre
from cinematica.modelo import Q_MAX, Q_MIN, R_PARA_BAIXO
from util import salvar_md, tabela_md

TOL_MM, TOL_GRAUS = 0.01, 0.01


def ida_e_volta(N, com_ramo, rng):
    ok, its, ep_max, eo_max, falhas = 0, [], 0.0, 0.0, []
    t0 = time.time()
    for _ in range(N):
        q = rng.uniform(Q_MIN, Q_MAX)
        T = fkine(q)
        try:
            qs, info = ikine(T, ramo=ramo_de(q) if com_ramo else None)
        except IKErro as e:
            falhas.append(str(e))
            continue
        T2 = fkine(qs)
        ep = 1000 * np.linalg.norm(T2[:3, 3] - T[:3, 3])
        eo = np.degrees(angulo_entre(T2[:3, :3], T[:3, :3]))
        ep_max, eo_max = max(ep_max, ep), max(eo_max, eo)
        dentro = np.all(qs >= Q_MIN - 1e-9) and np.all(qs <= Q_MAX + 1e-9)
        if ep < TOL_MM and eo < TOL_GRAUS and dentro:
            ok += 1
            its.append(info["iteracoes_total"])
    return {"N": N, "ok": ok, "taxa": 100 * ok / N, "ep_max": ep_max, "eo_max": eo_max,
            "it_media": float(np.mean(its)), "it_mediana": float(np.median(its)), "it_max": int(np.max(its)),
            "tempo_medio_ms": 1000 * (time.time() - t0) / N, "falhas": falhas}


def casos_de_erro():
    linhas = []
    casos = [("1 m à frente (fora do alcance)", [1.0, 0.0, 0.3]),
             ("encostado no ombro (exigiria |q4| > 120°)", [0.05, 0.0, 0.55]),
             ("acima da vaga do palete (alcançável)", [0.27, -0.53, 0.40])]
    for nome, p in casos:
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R_PARA_BAIXO, p
        try:
            q, info = ikine(T)
            linhas.append([nome, f"solução, ramo {info['ramo']}, {info['iteracoes_total']} iterações"])
        except IKErro as e:
            linhas.append([nome, f"IKErro → {e}"])
    return linhas


def main():
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    rng = np.random.default_rng(7)
    res = [("livre (semente no repouso)", ida_e_volta(N, False, rng)),
           ("mesmo ramo de q_i", ida_e_volta(N, True, rng))]
    linhas = [[nome, r["N"], f"{r['taxa']:.1f}%", f"{r['ep_max']:.2e}", f"{r['eo_max']:.2e}",
               f"{r['it_media']:.0f} (mediana {r['it_mediana']:.0f}, máx. {r['it_max']})",
               f"{r['tempo_medio_ms']:.0f}"] for nome, r in res]
    texto = ("### Parte B — ida e volta da IK\n\n"
             + tabela_md(["variante", "N", "sucesso", "erro máx. posição (mm)", "erro máx. orientação (°)",
                          "iterações (média)", "tempo médio (ms)"], linhas)
             + f"\nSucesso = erro < {TOL_MM} mm e < {TOL_GRAUS}° e solução dentro dos limites.\n\n"
             + "Casos de erro (a IK não devolve q inválido em silêncio):\n\n"
             + tabela_md(["pose pedida (ferramenta para baixo)", "resultado"], casos_de_erro()))
    for nome, r in res:
        for f in r["falhas"][:3]:
            texto += f"\n- falha ({nome}): {f}"
    print(texto)
    salvar_md("parteB_ik.md", texto)
    return 0 if all(r["taxa"] >= 95 for _, r in res) else 1


if __name__ == "__main__":
    sys.exit(main())
