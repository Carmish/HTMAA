# Shows every resistance the ohmmeter can display, and the limit above which
# all resistors are grouped into one bin.
# Needs matplotlib:  pip install matplotlib

import matplotlib.pyplot as plt

R_KNOWN = 1000       # reference resistor (ohms)
ADC_MAX = 1023       # highest ADC value
LIMIT = 150_000      # above this, everything goes in the same bin (ohms)

# Same formula as the Arduino code. N = 0 is skipped, because it means "Open".
adc = list(range(1, ADC_MAX + 1))
resistance = [R_KNOWN * (ADC_MAX / n - 1) for n in adc]
above = sum(r > LIMIT for r in resistance)

fig, ax = plt.subplots(figsize=(8, 4.5))
ax.grid(axis="y", color="0.9")
ax.set_axisbelow(True)

ax.scatter(adc, [r / 1000 for r in resistance], s=10, color="#2a78d6")
ax.axhline(LIMIT / 1000, color="black", linestyle=":", linewidth=1.5)
ax.text(ADC_MAX, LIMIT / 1000 + 15,
        f"Above {LIMIT // 1000} kΩ: only {above} possible values, grouped in one bin",
        ha="right", va="bottom")

ax.set_xlabel("ADC value N")
ax.set_ylabel("Resistance (kΩ)")
ax.set_xlim(-20, ADC_MAX + 20)
ax.set_ylim(-20, 1100)
ax.set_xticks([1, 200, 400, 600, 800, ADC_MAX])
ax.set_yticks([0, 250, 500, 750, 1000])
ax.spines[["top", "right"]].set_visible(False)

fig.tight_layout()
fig.savefig("adc_graph.pdf")            # for LaTeX
fig.savefig("adc_graph.png", dpi=200)
plt.show()