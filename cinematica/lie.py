"""Ferramentas de rotação (SO(3)): usadas no erro de orientação e nos testes."""
import numpy as np


def skew(w):
    """[w]: matriz antissimétrica tal que [w] v = w × v."""
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]])


def exp_so3(w, theta):
    """Rodrigues: e^[w]θ para eixo unitário w."""
    W = skew(w)
    return np.eye(3) + np.sin(theta) * W + (1 - np.cos(theta)) * W @ W


def log_so3(R):
    """Vetor de rotação φ (eixo·ângulo, rad) tal que exp([φ]) = R.

    Robusto perto de 0 e de 180°.
    """
    cos_t = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    theta = np.arccos(cos_t)
    if theta < 1e-9:
        # aproximação de 1ª ordem
        return 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if np.pi - theta < 1e-4:
        # perto de 180°: eixo pelo maior elemento da diagonal de (R + I)/2
        B = (R + np.eye(3)) / 2
        k = np.argmax(np.diag(B))
        eixo = B[:, k] / np.sqrt(max(B[k, k], 1e-12))
        return theta * eixo / np.linalg.norm(eixo)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(theta))
    return theta * w


def angulo_entre(R1, R2):
    """Ângulo (rad) da rotação R1ᵀ R2: o erro de orientação usado na Parte A."""
    return np.linalg.norm(log_so3(R1.T @ R2))


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
