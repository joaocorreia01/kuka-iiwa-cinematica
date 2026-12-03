"""Cenário 3 — transferência esteira -> palete usando a redundância (espaço nulo).

Ligado à célula do Projeto 1: a ferramenta sai de cima da caixa na esteira e
vai até a vaga livre no palete por um arco em torno da base (6 s, perfil
quíntico), apontando para baixo e girando junto com a base.

O iiwa tem 7 juntas para 6 coordenadas da tarefa: sobra 1 grau de liberdade,
o "giro do cotovelo" em torno da reta ombro–punho. O robô começa com o
cotovelo torcido (J6 a 117°, perto do limite de 120°), como pode acontecer
depois de outra tarefa. Duas execuções da MESMA tarefa:

  sem espaço nulo:  q̇ = J†(ẋ_d + K e)
  com espaço nulo:  q̇ = J†(ẋ_d + K e) + (I − J†J)·k₀·∇H,  H = −½ Σ (q_i/q_max,i)²

O termo extra só usa a direção que NÃO mexe a ferramenta: o cotovelo gira de
volta e as juntas se afastam dos limites, com o mesmo erro de rastreamento.

Uso:  python -m cenarios.cenario3_paletizacao [--viewer] [--mostrar]
"""
import numpy as np

from cinematica.ik import ikine
from cinematica.modelo import Q_HOME
from .controle import ControladorVelocidade
from .executar import argumentos, guinada_natural, resumo, rodar, salvar_csv
from .graficos import figura_comparacao, figura_tres_paineis
from .trajetorias import ArcoEmTornoDaBase

ACIMA_DA_CAIXA = [0.25, 0.62, 0.62]     # 7 cm acima da caixa na esteira
ACIMA_DA_VAGA = [0.27, -0.53, 0.40]     # acima da vaga livre na 2ª camada
COTOVELO_TORCIDO = np.radians([46, 61, 99, -39, -77, 117, 16])
K_NULO = 2.0


def main():
    args = argumentos(__doc__)
    psi = guinada_natural([ACIMA_DA_CAIXA], Q_HOME, ramo=(1, -1, 1))
    traj = ArcoEmTornoDaBase(ACIMA_DA_CAIXA, ACIMA_DA_VAGA, duracao=6.0, psi0=psi)
    p, R, _, _ = traj(0.0)
    T0 = np.eye(4)
    T0[:3, :3], T0[:3, 3] = R, p
    # mesma pose da ferramenta, mas com o cotovelo torcido (IK puxada para essa referência)
    q0, _ = ikine(T0, q0=COTOVELO_TORCIDO, q_ref=COTOVELO_TORCIDO, k_nulo=0.5)
    print("q inicial (°):", np.round(np.degrees(q0), 1))
    runs = []
    for k0, nome, rotulo in ((0.0, "sem_nulo", "sem espaço nulo"), (K_NULO, "com_nulo", "com espaço nulo (k₀·∇H)")):
        ctrl = ControladorVelocidade("dls", Kp=4.0, Ko=4.0, k_nulo=k0, objetivo="limites")
        d = rodar(traj, ctrl, q0, traj.duracao, viewer=args.viewer, extra=1.5, rotulo=rotulo)
        salvar_csv(d, f"cenario3_{nome}")
        figura_tres_paineis(d, f"Cenário 3 · esteira → palete em arco — {rotulo}", f"cenario3_{nome}")
        print(f"Cenário 3 ({rotulo}):", {k: round(v, 4) for k, v in resumo(d).items()})
        print("   pior |q_i|/q_max,i por junta:",
              np.round(np.max(np.abs(d["q"]), axis=0) / np.radians([170, 120, 170, 120, 170, 120, 175]), 2))
        runs.append(d)
    fig = figura_comparacao(runs, "Cenário 3 · mesma tarefa, sem × com uso da redundância (espaço nulo)",
                            "cenario3_comparacao", mostrar=args.mostrar)
    print("figura:", fig)


if __name__ == "__main__":
    main()
