"""Controle de velocidade por resolved-rate em malha fechada.

    q̇ = J†(q) · ( ẋ_d + K·(x_d − x) )      [+ (I − J†J)·k₀·∇H  no cenário 3]

- x = [p; orientação] MEDIDA no simulador; e = [p_d − p ; log(R_d Rᵀ)].
- J† = pseudo-inversa (pinv) ou DLS com amortecimento variável:
      λ² = 0                          se σ_min ≥ ε
      λ² = λ_max² · (1 − (σ_min/ε)²)  se σ_min < ε
  (só amortece perto da singularidade; longe dela DLS = pinv).
- Limites (catálogo KUKA), nesta ordem:
  1. posição: se a junta está a menos de `margem` do limite e o comando a
     empurra para fora, o comando dessa junta vira 0 (para a junta);
  2. velocidade: se algum |q̇_i| > q̇_max,i, TODO o vetor é dividido pelo mesmo
     fator (escalonamento). A ferramenta continua na mesma direção, só mais
     devagar, e o erro que sobra é corrigido pelo termo K·e.
"""
import numpy as np

from cinematica.jacobiana import jacobiana
from cinematica.lie import log_so3
from cinematica.manipulabilidade import gradiente_w
from cinematica.modelo import Q_MAX, Q_MIN, QD_MAX


class ControladorVelocidade:
    def __init__(self, metodo="pinv", Kp=4.0, Ko=4.0, eps=0.04, lam_max=0.04,
                 k_nulo=0.0, objetivo="limites", margem_graus=2.0, gradiente_a_cada=5):
        assert metodo in ("pinv", "dls")
        self.metodo = metodo
        self.K = np.diag([Kp] * 3 + [Ko] * 3)
        self.eps, self.lam_max = eps, lam_max
        self.k_nulo, self.objetivo = k_nulo, objetivo
        self.margem = np.radians(margem_graus)
        self._grad, self._n, self._a_cada = np.zeros(7), 0, gradiente_a_cada

    def __call__(self, q, p, R, p_d, R_d, v_d, w_d):
        J = jacobiana(q)
        e = np.concatenate([p_d - p, log_so3(R_d @ R.T)])
        xd_ref = np.concatenate([v_d, w_d]) + self.K @ e

        U, s, Vt = np.linalg.svd(J)            # J = U Σ Vᵀ, s decrescente
        smin = s[-1]
        if self.metodo == "pinv":
            lam2 = 0.0
            inv_s = 1.0 / s
        else:
            lam2 = 0.0 if smin >= self.eps else self.lam_max ** 2 * (1 - (smin / self.eps) ** 2)
            inv_s = s / (s ** 2 + lam2)
        J_inv = Vt[:6].T @ np.diag(inv_s) @ U.T  # 7x6
        qd = J_inv @ xd_ref

        if self.k_nulo > 0:                      # redundância: move o cotovelo sem mexer a ferramenta
            if self.objetivo == "w":               # subir a manipulabilidade
                if self._n % self._a_cada == 0:
                    self._grad = gradiente_w(q)
            else:                                   # afastar as juntas dos limites
                # H(q) = −½ Σ (q_i / q_max,i)²  →  ∇H_i = −q_i / q_max,i²
                self._grad = -q / Q_MAX ** 2
            self._n += 1
            n = Vt[6]                            # base do espaço nulo de J (7 juntas, 6 tarefas)
            qd = qd + n * (n @ (self.k_nulo * self._grad))

        qd_bruto = qd.copy()

        # 1) limites de posição
        trava = ((q >= Q_MAX - self.margem) & (qd > 0)) | ((q <= Q_MIN + self.margem) & (qd < 0))
        qd[trava] = 0.0
        # 2) limites de velocidade: escalonamento uniforme
        fator = np.max(np.abs(qd) / QD_MAX)
        if fator > 1.0:
            qd = qd / fator

        info = {
            "e": e, "sigma_min": smin, "w": float(np.prod(s)),
            "kappa": float(s[0] / smin) if smin > 0 else np.inf,
            "lambda": np.sqrt(lam2), "qd_bruto": qd_bruto,
            "escala": max(fator, 1.0), "trava_posicao": bool(trava.any()),
        }
        return qd, info
