#!/usr/bin/env python3
"""Plot the torque-to-pressure mapping of the real bridge.

Uses compute_u / compute_pad_pressures from screw_torque.py with the values in
config/bridge_real.yaml. Update the constants below if the yaml changes.

    python3 scripts/plot_pad_mapping.py [output.png]
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "kinova_haptic_teleop", "kinova_haptic_teleop"))
from screw_torque import compute_u, compute_pad_pressures  # noqa: E402
dead, tmax, bias, span = 0.025, 2.5, 0.2, 40.0   # config/bridge_real.yaml
tau = np.linspace(-3.0, 3.0, 1201)
pA, pB = zip(*(compute_pad_pressures(compute_u(t, dead, tmax), bias, span) for t in tau))
fig, ax = plt.subplots(figsize=(7, 3.6), dpi=150)
ax.plot(tau, pA, color="#1f6fb2", lw=2, label="group A (tightening, wired)")
ax.plot(tau, pB, color="#d9822b", lw=2, ls="--", label="group B (loosening, logged only)")
for x in (-tmax, -dead, dead, tmax):
    ax.axvline(x, color="0.75", lw=0.8, zorder=0)
ax.annotate("deadband ±0.025 Nm", xy=(0, bias), xytext=(0.3, 12), fontsize=8,
            arrowprops=dict(arrowstyle="->", color="0.4"))
ax.annotate("saturation at τ_max = 2.5 Nm", xy=(tmax, bias + span), xytext=(0.2, 34), fontsize=8,
            arrowprops=dict(arrowstyle="->", color="0.4"))
ax.set_xlabel("tared screw torque τ (Nm)")
ax.set_ylabel("pad target (kPa)")
ax.set_title("Torque-to-pressure mapping (config/bridge_real.yaml)", fontsize=10)
ax.grid(True, ls=":", lw=0.6)
ax.legend(fontsize=8, loc="lower right", bbox_to_anchor=(1.0, 0.06))
fig.tight_layout()
fig.savefig(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "docs", "pad_mapping.png"))
