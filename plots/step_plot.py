# Shows how large one ADC step is, in percent of the resistor value,
# and where it is below 1 %, 5 % and 10 %.
# Needs matplotlib:  pip install matplotlib

import math
import matplotlib.pyplot as plt

R_KNOWN = 1000         # reference resistor (ohms)
ADC_MAX = 1023         # highest ADC value
LIMITS = [0.5, 1, 5, 10]    # percent

def step_percent(r):
    return (r + R_KNOWN) ** 2 / (ADC_MAX * R_KNOWN * r) * 100

def crossings(percent):
    """The two resistances (ohms) where the step is exactly this many percent."""
    b = ADC_MAX * percent / 100 - 2
    root = math.sqrt(b ** 2 - 4)
    return R_KNOWN * (b - root) / 2, R_KNOWN * (b + root) / 2

def name(r):
    r = float(f"{r:.2g}")
    return f"{r / 1000:g} kΩ" if r >= 1000 else f"{r:g} Ω"

fig, ax = plt.subplots(figsize=(8, 5))
r_values = [10 ** (0.5 + i * 5.5 / 500) for i in range(501)]   # 3 ohm to 1 Mohm
ax.plot(r_values, [step_percent(r) for r in r_values], color="#2a78d6", linewidth=2)

for percent in LIMITS:
    low, high = crossings(percent)
    print(f"Below {percent} %: {low:.1f} ohm to {high:.0f} ohm")
    ax.axhline(percent, color="black", linestyle=":", linewidth=1.2)
    ax.plot([low, high], [percent, percent], "o", color="#2a78d6",
            markeredgecolor="white", markersize=9)
    ax.text(R_KNOWN, percent * 1.06, f"Below {percent}%: {name(low)} to {name(high)}",
            ha="center", va="bottom")

ax.set_xscale("log")
ax.set_yscale("log")
ax.set_xlim(3, 1_000_000)
ax.set_ylim(0.2, 150)
ax.set_xticks([10, 100, 1e3, 1e4, 1e5, 1e6], ["10 Ω", "100 Ω", "1 kΩ", "10 kΩ", "100 kΩ", "1 MΩ"])
ax.set_yticks([0.5, 1, 5, 10, 100], ["0.5%","1%", "5%", "10%", "100%"])
ax.minorticks_off()
ax.set_xlabel("Resistor value")
ax.set_ylabel("One ADC step (% of resistor value)")
ax.spines[["top", "right"]].set_visible(False)

fig.tight_layout()
fig.savefig("step_graph.pdf")            # for LaTeX
fig.savefig("step_graph.png", dpi=200)
plt.show()