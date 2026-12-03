import numpy as np
LIM = [85, 85, 100, 75, 130, 135, 135]
d = np.genfromtxt("figuras/cenario2_pinv.csv", delimiter=",", names=True)
for i in range(1, 8):
    cmd = np.degrees(np.abs(d[f"qd_cmd{i}"]).max())
    med = np.degrees(np.abs(d[f"qd{i}"]).max())
    print(f"J{i}: limite {LIM[i-1]:3d} | comandado máx {cmd:5.0f} | medido máx {med:5.0f}  (°/s)")
