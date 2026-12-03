"""Cenário 1 — movimento cartesiano a velocidade controlada, longe de singularidades.

Passe em linha reta na frente do robô, entre o palete e a esteira (como um
passe de inspeção/leitura de etiquetas): 0,50 m em y, a 0,10 m/s constante,
com rampas de 0,2 m/s² (perfil trapezoidal), ferramenta sempre apontando para
baixo. Ao longo dessa reta σ_min fica em torno de 0,21–0,23 (ver Parte C).

Uso:  python -m cenarios.cenario1_reta [--viewer] [--mostrar]
"""
from cinematica.lie import Rz
from cinematica.modelo import R_PARA_BAIXO, Q_HOME
from .controle import ControladorVelocidade
from .executar import argumentos, guinada_natural, q_inicial, resumo, rodar, salvar_csv
from .graficos import figura_tres_paineis
from .trajetorias import Reta

P0, P1 = [0.55, -0.25, 0.30], [0.55, 0.25, 0.30]


def main():
    args = argumentos(__doc__)
    psi = guinada_natural([P0, P1], Q_HOME, ramo=(1, -1, 1))
    traj = Reta(P0, P1, v_max=0.10, a_max=0.20, R=Rz(psi) @ R_PARA_BAIXO)
    q0 = q_inicial(traj, Q_HOME, ramo=(1, -1, 1))
    ctrl = ControladorVelocidade("dls", Kp=4.0, Ko=4.0)
    dados = rodar(traj, ctrl, q0, traj.duracao, viewer=args.viewer, rotulo="DLS")
    salvar_csv(dados, "cenario1_reta")
    fig = figura_tres_paineis(dados, "Cenário 1 · reta a 0,10 m/s (perfil trapezoidal), longe de singularidades",
                              "cenario1_reta", mostrar=args.mostrar)
    print("Cenário 1:", {k: round(v, 4) for k, v in resumo(dados).items()})
    print("figura:", fig)


if __name__ == "__main__":
    main()
