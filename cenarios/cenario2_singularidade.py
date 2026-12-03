"""Cenário 2 — passagem pela singularidade de fronteira (cotovelo esticado, q4 = 0).

O robô estende o braço à frente (em +x, ferramenta para baixo, 10 cm acima
do nível da base), como para alcançar uma peça deixada longe demais. O alvo
atravessa a borda do espaço de trabalho (centro do punho a 0,82 m do ombro) e
vai 1 cm além dela antes de voltar: no caminho o cotovelo estica (q4 → 0) e
σ_min → 0. O mesmo caminho é
executado duas vezes: com pseudo-inversa pura e com DLS (λ variável com σ_min).

Uso:  python -m cenarios.cenario2_singularidade [--viewer] [--mostrar]
"""
import numpy as np

from cinematica.lie import Rz
from cinematica.modelo import R_PARA_BAIXO, D_COTOVELO_PUNHO, D_OMBRO_COTOVELO, D_PUNHO_FLANGE, OMBRO, Q_HOME
from .controle import ControladorVelocidade
from .executar import argumentos, guinada_natural, q_inicial, resumo, rodar, salvar_csv
from .graficos import figura_comparacao, figura_tres_paineis
from .trajetorias import IdaEVolta

Y, Z = 0.0, 0.10            # à frente do robô, entre a esteira e o palete
X0 = 0.50
FOLGA = -0.01               # negativo = o alvo passa 1 cm além da borda do alcance


def x_na_borda(folga=FOLGA):
    """x em que o centro do punho fica a (0,82 m − folga) do ombro."""
    r = D_OMBRO_COTOVELO + D_COTOVELO_PUNHO - folga
    dz = Z + D_PUNHO_FLANGE - OMBRO[2]
    return np.sqrt(r ** 2 - Y ** 2 - dz ** 2)


def main():
    args = argumentos(__doc__)
    p0, p1 = [X0, Y, Z], [x_na_borda(), Y, Z]
    psi = guinada_natural(np.linspace(p0, [x_na_borda(0.002), Y, Z], 6), Q_HOME, ramo=(1, -1, 1))
    traj = IdaEVolta(p0, p1, v_max=0.15, a_max=0.3, pausa=0.5, R=Rz(psi) @ R_PARA_BAIXO)
    q0 = q_inicial(traj, Q_HOME, ramo=(1, -1, 1))
    runs = []
    for metodo, rotulo in (("pinv", "pseudo-inversa"), ("dls", "DLS")):
        ctrl = ControladorVelocidade(metodo, Kp=4.0, Ko=4.0, eps=0.04, lam_max=0.04)
        d = rodar(traj, ctrl, q0, traj.duracao, viewer=args.viewer, rotulo=rotulo)
        salvar_csv(d, f"cenario2_{metodo}")
        figura_tres_paineis(d, f"Cenário 2 · braço estendido à frente até a borda do alcance — {rotulo}",
                            f"cenario2_{metodo}")
        print(f"Cenário 2 ({rotulo}):", {k: round(v, 4) for k, v in resumo(d).items()})
        runs.append(d)
    fig = figura_comparacao(runs, "Cenário 2 · pseudo-inversa × DLS perto da singularidade de fronteira (q4 → 0)",
                            "cenario2_comparacao", mostrar=args.mostrar)
    print("figura:", fig)


if __name__ == "__main__":
    main()
