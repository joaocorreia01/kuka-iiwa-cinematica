"""Interface mínima com o MuJoCo usada por todos os scripts.

- Juntas no MODO DE VELOCIDADE: os atuadores do iiwa14_velocidade.xml são
  servos de velocidade (torque = kv·(ctrl − q̇)); ctrl é a velocidade desejada
  em rad/s, saturada pelo próprio atuador no limite do catálogo (ctrlrange).
- Compensação de gravidade: qfrc_applied = qfrc_bias, como o controlador da
  KUKA faz; assim o servo de velocidade só cuida da inércia.
- Tudo o que os gráficos mostram é LIDO daqui: qpos, qvel, pose e velocidade
  do site da flange.
"""
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

CENA = Path(__file__).resolve().parent / "cena.xml"
SITE = "attachment_site"


class Simulacao:
    def __init__(self, viewer=False, tempo_real=True):
        self.m = mujoco.MjModel.from_xml_path(str(CENA))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, SITE)
        self.dt = self.m.opt.timestep
        self.tempo_real = tempo_real
        self.viewer = None
        if viewer:
            self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
        self._t0_real = None
        self._passos = 0

    # ----------------------------------------------------------- estado
    def definir_q(self, q):
        """Coloca o robô em q, parado (cinemática pura: não avança o tempo)."""
        self.d.qpos[:7] = q
        self.d.qvel[:] = 0.0
        self.d.ctrl[:] = 0.0
        mujoco.mj_forward(self.m, self.d)
        self.sincronizar(forcar=True)

    def q(self):
        return self.d.qpos[:7].copy()

    def qd(self):
        return self.d.qvel[:7].copy()

    def pose(self):
        """Pose da flange lida no simulador: (p, R)."""
        p = self.d.site_xpos[self.site].copy()
        R = self.d.site_xmat[self.site].reshape(3, 3).copy()
        return p, R

    def T(self):
        p, R = self.pose()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p
        return T

    def velocidade_ferramenta(self):
        """(v, ω) da flange medidos no simulador, no referencial do mundo."""
        res = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_SITE, self.site, res, 0)
        return res[3:].copy(), res[:3].copy()

    def jacobiana_simulador(self):
        """J do próprio MuJoCo no site (para conferir a nossa): [Jv; Jω] 6x7."""
        jacp = np.zeros((3, self.m.nv))
        jacr = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self.d, jacp, jacr, self.site)
        return np.vstack([jacp[:, :7], jacr[:, :7]])

    def alvo(self, p):
        """Move a esfera azul que marca x_d(t)."""
        self.d.mocap_pos[0] = p

    # ----------------------------------------------------------- dinâmica
    def passo(self, qd_cmd):
        """Um passo de física com as juntas comandadas em velocidade."""
        self.d.ctrl[:7] = qd_cmd
        self.d.qfrc_applied[:7] = self.d.qfrc_bias[:7]
        mujoco.mj_step(self.m, self.d)
        self._passos += 1
        self.sincronizar()

    def sincronizar(self, forcar=False):
        if self.viewer is None:
            return
        if forcar or self._passos % 8 == 0:
            self.viewer.sync()
        if self.tempo_real:
            if self._t0_real is None:
                self._t0_real = time.time() - self.d.time
            atraso = self.d.time - (time.time() - self._t0_real)
            if atraso > 0:
                time.sleep(atraso)

    def segurar(self, segundos):
        """Mantém o robô parado (velocidade zero) por alguns segundos."""
        for _ in range(int(segundos / self.dt)):
            self.passo(np.zeros(7))

    def aberto(self):
        return self.viewer is None or self.viewer.is_running()

    def fechar(self):
        if self.viewer is not None:
            self.viewer.close()
