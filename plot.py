import numpy as np
import matplotlib.pyplot as plt


road_length = 50;
time_duration = 100;
dx = 0.1          # ROAD_SEGMENT_LENGTH
dt = 0.1         # TIME_STEP
save_every = 5   # must match SAVE_EVERY

rho = np.loadtxt("results/density.csv", delimiter=",")  # shape: (num_saved, num_cells)
n_saved, n_cells = rho.shape



plt.figure(figsize=(8, 6))
plt.imshow(
    rho,
    origin="lower",
    aspect="auto",
    extent=[-road_length / 2, road_length / 2, 0, time_duration],
    cmap="viridis",
    vmin=0, vmax=1,
)
plt.colorbar(label="Density ρ")
plt.xlabel("Position x")
plt.ylabel("Time t")
plt.title("LWR traffic density (Godunov)")
plt.savefig("results/xt_density.png", dpi=200, bbox_inches="tight")
plt.show()