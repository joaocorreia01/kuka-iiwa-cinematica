import numpy as np

LIM = np.array([85, 85, 100, 75, 130, 135, 135])  # °/s, catálogo

for arq in ("figuras/cenario2_pinv.csv", "figuras/cenario2_dls.csv"):
    d = np.genfromtxt(arq, delimiter=",", names=True)
    t = d["t"]
    qd = np.degrees(np.column_stack([d[f"qd{i}"] for i in range(1, 8)]))
    q4 = np.degrees(d["q4"])
    print(f"\n=== {arq}")
    frac = np.abs(qd) / LIM
    k, j = np.unravel_index(np.argmax(frac), frac.shape)
    print(f"pior: J{j+1} a {qd[k, j]:.0f} °/s ({100*frac[k, j]:.0f}% do limite) em t = {t[k]:.3f} s")
    acima = np.flatnonzero(frac.max(axis=1) > 1.02)
    if acima.size:
        print(f"acima do limite entre t = {t[acima[0]]:.3f} e {t[acima[-1]]:.3f} s")
    print(f"q4: começa em {q4[0]:.1f}°, mín {q4.min():.2f}°, máx {q4.max():.2f}°, termina em {q4[-1]:.1f}°")
    troca = np.flatnonzero(np.diff(np.sign(q4)) != 0)
    print("q4 trocou de sinal em t =", np.round(t[troca + 1], 3) if troca.size else "nunca")
