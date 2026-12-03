import sys
import numpy as np
import matplotlib.pyplot as plt

arq = sys.argv[1] if len(sys.argv) > 1 else "figuras/cenario1_reta.csv"
d = np.genfromtxt(arq, delimiter=",", names=True)
t = d["t"]

fig, ax = plt.subplots(7, 1, figsize=(9, 12), sharex=True)
for i in range(1, 8):
    cmd = np.degrees(d[f"qd_cmd{i}"])
    med = np.degrees(d[f"qd{i}"])
    erro = med - cmd
    # atraso: deslocamento que melhor alinha medido com comandado
    lags = range(0, 50)
    atraso = min(lags, key=lambda k: np.mean((med[k:] - cmd[:len(cmd) - k]) ** 2))
    print(f"J{i}: erro máx {np.abs(erro).max():6.2f} °/s | RMS {np.sqrt(np.mean(erro**2)):5.2f} °/s"
          f" | atraso ≈ {atraso * (t[1] - t[0]) * 1000:.0f} ms")
    ax[i - 1].plot(t, cmd, "--", label="comandado")
    ax[i - 1].plot(t, med, label="medido")
    ax[i - 1].set_ylabel(f"q̇{i} (°/s)")
ax[0].legend()
ax[-1].set_xlabel("tempo (s)")
fig.suptitle(f"Servo de velocidade: comandado × medido ({arq})")
fig.tight_layout()
fig.savefig("figuras/verificacao_servo.png", dpi=120)
plt.show()