"""Laço comum dos cenários: referência -> controlador -> simulador -> registro."""
import argparse
import csv
from pathlib import Path

import numpy as np

from cinematica.ik import ikine
from simulacao.sim import Simulacao

FIGURAS = Path(__file__).resolve().parent.parent / "figuras"


def argumentos(descricao):
    ap = argparse.ArgumentParser(description=descricao)
    ap.add_argument("--viewer", action="store_true", help="abre o visualizador do MuJoCo (tempo real)")
    ap.add_argument("--mostrar", action="store_true", help="abre a figura no fim")
    return ap.parse_args()


def guinada_natural(pontos, q_ref, ramo=None):
    """Escolhe o giro ψ da ferramenta em torno da vertical (ferramenta para baixo)
    que deixa as juntas mais longe dos limites ao longo dos pontos do caminho.

    Para uma ferramenta simétrica (sensor, ventosa) qualquer ψ serve; escolher
    mal faz uma junta (J7, na 1ª versão) bater no limite no meio do movimento.
    """
    from cinematica.ik import IKErro
    from cinematica.lie import Rz
    from cinematica.modelo import Q_MAX, R_PARA_BAIXO
    pontos = np.atleast_2d(pontos)
    melhor = (np.inf, 0.0)
    for psi in np.radians(np.arange(-180, 180, 15)):
        q, custo = np.array(q_ref, float), 0.0
        try:
            for p in pontos:
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = Rz(psi) @ R_PARA_BAIXO, p
                q, _ = ikine(T, q0=q, ramo=ramo, tentativas=5)
                custo = max(custo, np.max(np.abs(q) / Q_MAX))
        except IKErro:
            continue
        if custo < melhor[0]:
            melhor = (custo, psi)
    return melhor[1]


def q_inicial(traj, q_ref, ramo=None):
    """Configuração inicial: IK da primeira pose da trajetória."""
    p, R, _, _ = traj(0.0)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    q, _ = ikine(T, q0=q_ref, ramo=ramo)
    return q


def rodar(traj, controlador, q0, duracao, viewer=False, extra=0.5, rotulo=""):
    """Executa e devolve um dict de arrays com tudo o que foi MEDIDO."""
    sim = Simulacao(viewer=viewer)
    sim.definir_q(q0)
    if viewer:
        sim.segurar(1.0)
    n = int((duracao + extra) / sim.dt)
    log = {k: [] for k in ("t", "q", "qd", "qd_cmd", "qd_bruto", "p", "p_d", "v", "v_d",
                           "e", "w", "sigma_min", "kappa", "lambda", "escala", "trava")}
    for k in range(n):
        t = k * sim.dt
        p_d, R_d, v_d, w_d = traj(t)
        q, qd = sim.q(), sim.qd()
        p, R = sim.pose()
        v, _ = sim.velocidade_ferramenta()
        cmd, info = controlador(q, p, R, p_d, R_d, v_d, w_d)
        for chave, valor in (("t", t), ("q", q), ("qd", qd), ("qd_cmd", cmd), ("qd_bruto", info["qd_bruto"]),
                             ("p", p), ("p_d", p_d), ("v", v), ("v_d", v_d), ("e", info["e"]),
                             ("w", info["w"]), ("sigma_min", info["sigma_min"]), ("kappa", info["kappa"]),
                             ("lambda", info["lambda"]), ("escala", info["escala"]),
                             ("trava", info["trava_posicao"])):
            log[chave].append(valor)
        sim.alvo(p_d)
        sim.passo(cmd)
        if not sim.aberto():
            break
    if viewer:
        sim.segurar(1.0)
    sim.fechar()
    dados = {k: np.array(v) for k, v in log.items()}
    dados["rotulo"] = rotulo
    return dados


def salvar_csv(dados, nome):
    FIGURAS.mkdir(exist_ok=True)
    cab = ["t"] + [f"q{i}" for i in range(1, 8)] + [f"qd{i}" for i in range(1, 8)] \
        + [f"qd_cmd{i}" for i in range(1, 8)] + [f"qd_bruto{i}" for i in range(1, 8)] \
        + ["x", "y", "z", "x_d", "y_d", "z_d", "vx", "vy", "vz", "vx_d", "vy_d", "vz_d",
           "e_px", "e_py", "e_pz", "e_ox", "e_oy", "e_oz", "w", "sigma_min", "kappa", "lambda",
           "escala_vel", "trava_pos"]
    linhas = np.column_stack([dados["t"], dados["q"], dados["qd"], dados["qd_cmd"], dados["qd_bruto"],
                              dados["p"], dados["p_d"], dados["v"], dados["v_d"], dados["e"],
                              dados["w"], dados["sigma_min"], dados["kappa"], dados["lambda"],
                              dados["escala"], dados["trava"].astype(float)])
    caminho = FIGURAS / f"{nome}.csv"
    with open(caminho, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(cab)
        wr.writerows(np.round(linhas, 6))
    return caminho


def resumo(dados):
    e_p = np.linalg.norm(dados["e"][:, :3], axis=1)
    e_o = np.linalg.norm(dados["e"][:, 3:], axis=1)
    return {
        "erro_pos_max_mm": 1000 * e_p.max(),
        "erro_pos_rms_mm": 1000 * np.sqrt(np.mean(e_p ** 2)),
        "erro_ori_max_graus": np.degrees(e_o.max()),
        "qd_bruto_pico_graus_s": np.degrees(np.abs(dados["qd_bruto"]).max()),
        "qd_medido_pico_graus_s": np.degrees(np.abs(dados["qd"]).max()),
        "w_min": dados["w"].min(),
        "sigma_min_min": dados["sigma_min"].min(),
        "tempo_saturado_s": float(np.sum(dados["escala"] > 1.0) * (dados["t"][1] - dados["t"][0])),
    }
