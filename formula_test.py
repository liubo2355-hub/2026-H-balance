import matplotlib.pyplot as plt

fig, ax = plt.subplots(figsize=(5, 1))
ax.text(0.5, 0.5, r"$v_{allow}=\min(40\,\mathrm{mm/s},\sqrt{2\cdot100\,\mathrm{mm/s^2}\cdot d})$", ha="center", va="center", fontsize=18)
ax.axis("off")
fig.savefig("formula_test3.png", dpi=200, bbox_inches="tight", transparent=True)
