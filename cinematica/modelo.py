"""Parâmetros do KUKA LBR iiwa 14 R820 usados em toda a cinemática.

Formulação: DENAVIT–HARTENBERG CLÁSSICO (Spong; Siciliano et al., cap. 2):

    A_i(q_i) = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i),   θ_i = q_i
    T(q) = A_1 · A_2 · ... · A_7

- Frame {0}: a base do robô (corpo "base" do iiwa14.xml), z para cima.
- Frame {7}: o site "attachment_site" do modelo, na face da flange. Com a
  tabela abaixo ele coincide EXATAMENTE com o site do MuJoCo (posição e
  orientação), então não é preciso transformação extra de ferramenta.
- A tabela foi obtida do iiwa14.xml do MuJoCo Menagerie: em q = 0 o braço fica
  esticado para cima; os eixos alternam entre z e ±y (J2 em +y, J4 em −y,
  J6 em +y). Nenhuma junta precisa de offset (θ_i = q_i) nem de sinal trocado.
  O teste testes/test_fk_simulador.py confere isso contra o simulador.

Comprimentos: d1 = 0,1575 + 0,2025 = 0,36 m (base → ombro); d3 = 0,2045 + 0,2155
= 0,42 m (ombro → cotovelo); d5 = 0,1845 + 0,2155 = 0,40 m (cotovelo → punho);
d7 = 0,081 + 0,045 = 0,126 m (punho → face da flange).
"""
import numpy as np

N_JUNTAS = 7

# Tabela DH clássica: (a_i [m], α_i [rad], d_i [m]); θ_i = q_i (sem offset)
DH = np.array([
    # a     alpha        d
    [0.0, -np.pi / 2, 0.360],   # J1: base
    [0.0, +np.pi / 2, 0.000],   # J2: ombro
    [0.0, +np.pi / 2, 0.420],   # J3: braço
    [0.0, -np.pi / 2, 0.000],   # J4: cotovelo
    [0.0, -np.pi / 2, 0.400],   # J5: antebraço
    [0.0, +np.pi / 2, 0.000],   # J6: punho
    [0.0, 0.0, 0.126],          # J7: flange
])

# Comprimentos usados na análise geométrica
OMBRO = np.array([0.0, 0.0, 0.36])   # interseção de J1, J2, J3
D_OMBRO_COTOVELO = 0.42              # J2 -> J4
D_COTOVELO_PUNHO = 0.40              # J4 -> J6 (centro do punho)
D_PUNHO_FLANGE = 0.126               # J6 -> flange, ao longo do eixo z da ferramenta

# Limites de posição (rad): os mesmos do iiwa14.xml e do catálogo KUKA
Q_MAX = np.array([2.96706, 2.0944, 2.96706, 2.0944, 2.96706, 2.0944, 3.05433])
Q_MIN = -Q_MAX

# Limites de velocidade (catálogo KUKA LBR iiwa 14 R820), em °/s e rad/s
QD_MAX_GRAUS = np.array([85.0, 85.0, 100.0, 75.0, 130.0, 135.0, 135.0])
QD_MAX = np.radians(QD_MAX_GRAUS)

# Torques máximos (catálogo), N·m: usados como forcerange dos atuadores na cena
TAU_MAX = np.array([320.0, 320.0, 176.0, 176.0, 110.0, 40.0, 40.0])

# Pose de repouso (keyframe "home" do Menagerie)
Q_HOME = np.array([0.0, 0.785398, 0.0, -1.5708, 0.0, 0.0, 0.0])

# Ferramenta apontando para baixo (z da ferramenta = -z do mundo): rotação de 180° em x
R_PARA_BAIXO = np.diag([1.0, -1.0, -1.0])
