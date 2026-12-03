"""Medidas de manipulabilidade a partir dos valores singulares de J."""
import numpy as np

from .jacobiana import jacobiana


def medidas(J):
    """Devolve dict com w = sqrt(det(J Jᵀ)), σ_min, σ_max e κ = σ_max/σ_min.

    w é o produto dos valores singulares (o "volume" do elipsoide de velocidade).
    """
    s = np.linalg.svd(J, compute_uv=False)
    sigma_min, sigma_max = s[-1], s[0]
    return {
        "w": float(np.prod(s)),
        "sigma_min": float(sigma_min),
        "sigma_max": float(sigma_max),
        "kappa": float(sigma_max / sigma_min) if sigma_min > 1e-12 else float("inf"),
        "sigmas": s,
    }


def medidas_q(q):
    return medidas(jacobiana(q))


def elipsoide_velocidade(q):
    """Semi-eixos do elipsoide de velocidade LINEAR {ṗ = Jv q̇ : |q̇| ≤ 1}.

    Os eixos são os vetores singulares à esquerda de Jv, com comprimento σ_i.
    Devolve (centro, eixos 3x3 com um eixo por coluna, σ).
    """
    from .fk import fkine
    Jv = jacobiana(q)[:3]
    U, s, _ = np.linalg.svd(Jv)
    return fkine(q)[:3, 3], U * s, s


def gradiente_w(q, h=1e-5):
    """∇_q w por diferenças centrais (usado no cenário 3, espaço nulo)."""
    g = np.zeros(len(q))
    for i in range(len(q)):
        dq = np.zeros(len(q))
        dq[i] = h
        g[i] = (medidas_q(q + dq)["w"] - medidas_q(q - dq)["w"]) / (2 * h)
    return g
