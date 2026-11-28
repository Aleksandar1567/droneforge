#!/usr/bin/env python3
"""Plot flight.csv produced by ./build/droneforge  ->  python3 tools/plot.py flight.csv [out.png]"""
import csv, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

src = sys.argv[1] if len(sys.argv) > 1 else "flight.csv"
out = sys.argv[2] if len(sys.argv) > 2 else "flight.png"
rows = list(csv.DictReader(open(src)))
col = lambda k: [float(r[k]) for r in rows]
t = col("t")

fig, ax = plt.subplots(2, 2, figsize=(11, 7))
ax[0][0].plot(col("x"), col("y")); ax[0][0].set_title("Top view (x, y) [m]"); ax[0][0].axis("equal"); ax[0][0].grid(True)
for k in ("x", "y", "z"): ax[0][1].plot(t, col(k), label=k)
ax[0][1].set_title("Position [m]"); ax[0][1].legend(); ax[0][1].grid(True)
for k in ("roll", "pitch", "yaw"): ax[1][0].plot(t, col(k), label=k)
ax[1][0].set_title("Attitude [rad]"); ax[1][0].legend(); ax[1][0].grid(True)
for k in ("m0", "m1", "m2", "m3"): ax[1][1].plot(t, col(k), label=k, lw=0.8)
ax[1][1].set_title("Motors [0..1]"); ax[1][1].legend(); ax[1][1].grid(True)
for a in ax.flat: a.set_xlabel("t [s]") if a is not ax[0][0] else None
plt.tight_layout(); plt.savefig(out, dpi=110)
print("saved", out)
