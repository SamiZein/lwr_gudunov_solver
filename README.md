# LWR Traffic-Flow Solver — Godunov Finite-Volume Scheme

A C++ implementation of the **Lighthill–Whitham–Richards (LWR) traffic-flow model**, using a first-order Godunov finite-volume scheme to simulate traffic density along a road containing a signalized intersection.

The project investigates how a traffic queue forms during a red light and dissipates after the signal turns green. It also evaluates numerical accuracy across multiple spatial resolutions by comparing the computed density profile against an analytical solution.

## Overview

The LWR model describes traffic as a one-dimensional conservation law, treating vehicles as a continuous density field rather than tracking individual cars.

This implementation simulates traffic along a 50-unit road with a signalized intersection at its midpoint. Traffic initially travels at a uniform density. When the signal turns red, the flow across the intersection is interrupted, producing a queue upstream of the signal. Once the signal turns green, the resulting waves propagate through the road as the queue dissipates.

The solver uses a conservative finite-volume update, with interface fluxes determined by solving the local Riemann problems associated with the Greenshields fundamental diagram.

## Mathematical Model

The LWR model is expressed as the scalar conservation law

\[
\frac{\partial \rho}{\partial t}
+
\frac{\partial q(\rho)}{\partial x}
=0
\]

where \(\rho(x,t)\) represents vehicle density and \(q(\rho)\) represents traffic flow.

### Greenshields fundamental diagram

The implementation uses the Greenshields velocity-density relationship:

\[
v(\rho)=v_{\max}\left(1-\frac{\rho}{\rho_{\max}}\right)
\]

The corresponding flow function is

\[
q(\rho)=\rho v(\rho)
=
v_{\max}\rho\left(1-\frac{\rho}{\rho_{\max}}\right)
\]

This produces a concave quadratic flux function, with maximum flow occurring at the critical density:

\[
\rho_c=\frac{\rho_{\max}}{2}
\]

The distinction between densities below and above the critical density determines the direction of characteristic wave propagation and the behavior of Riemann solutions.

## Numerical Method

### Godunov finite-volume scheme

The road is discretized into uniform spatial cells. Each cell stores its average traffic density, and the density is advanced in time using the conservative finite-volume update:

\[
\rho_i^{n+1}
=
\rho_i^n
-
\frac{\Delta t}{\Delta x}
\left(
\hat q_{i+1/2}^n-\hat q_{i-1/2}^n
\right)
\]

where \(\hat q_{i+1/2}\) is the numerical flux at the interface between adjacent cells.

The Godunov flux is determined from the entropy solution of the local Riemann problem. For the concave Greenshields flux, the implementation distinguishes between two wave configurations:

- **Shock waves:** For increasing density states, the shock speed is calculated using the Rankine–Hugoniot condition:

  \[
  s=\frac{q(\rho_R)-q(\rho_L)}{\rho_R-\rho_L}
  \]

  The direction of propagation determines which side supplies the interface flux.

- **Rarefaction waves:** For decreasing density states, the solver evaluates the rarefaction solution at the interface. Depending on the states relative to the critical density, the resulting flux is evaluated at the left state, right state, or critical density.

This allows the numerical scheme to handle both compressive shocks and expanding rarefaction fans while maintaining a flux-based update.

### CFL-constrained time stepping

The time step is selected according to a Courant–Friedrichs–Lewy condition:

\[
\Delta t
=
\frac{\mathrm{CFL}\,\Delta x}{v_{\max}}
\]

The implementation uses a CFL number of 0.9. The time step is recalculated for each spatial resolution to maintain the stability constraint as the grid is refined.

### Signalized intersection

A signalized intersection is placed at the midpoint of the road.

The signal follows a 100-unit cycle, with the first 30% of each cycle spent in the red phase and the remaining 70% in the green phase.

During the red phase, the numerical update blocks traffic flow across the intersection while updating the road segments on either side independently. During the green phase, the regular Godunov flux is applied across the intersection.

This produces a traffic queue upstream of the signal during the red phase and allows it to dissipate after the signal turns green.

## Numerical Experiments

The solver runs the same traffic scenario using six spatial resolutions:

| Resolution | Number of cells |
|---|---:|
| 1 | 100 |
| 2 | 200 |
| 3 | 400 |
| 4 | 800 |
| 5 | 1,600 |
| 6 | 3,200 |

For each resolution, the implementation calculates the discrete \(L^1\) error between the numerical density profile and a piecewise analytical density profile at the final simulation time.

The observed convergence order between successive resolutions is estimated using:

\[
p \approx
\log_2\left(
\frac{E_{\Delta x}}{E_{\Delta x/2}}
\right)
\]

where \(E_{\Delta x}\) denotes the \(L^1\) error at a particular spatial resolution.

The density history from the 1,600-cell simulation is also exported for visualization.

## Visualization

The accompanying Python script uses NumPy and Matplotlib to generate a space-time density heatmap from the exported simulation data.

The visualization displays traffic density as a function of road position and simulation time, making the formation and subsequent dissipation of the traffic queue visible.

To generate the visualization, run:

```bash
python3 plot.py
```

The resulting image is saved to `results/xt_density.png`.

## Build and Run

### Requirements

- C++ compiler supporting C++11 or later
- Python 3
- NumPy
- Matplotlib

### Compile

From the repository root:

```bash
g++ -std=c++17 -O2 main.cpp -o lwr_solver
```

### Run the simulation

Ensure the results directory exists, then execute:

```bash
mkdir -p results
./lwr_solver
```

The simulation writes the density history to:

```text
results/density.csv
```

It also prints queue-clearance estimates and observed convergence orders for the successive spatial resolutions.

### Generate the visualization

Install the Python dependencies if necessary:

```bash
python3 -m pip install numpy matplotlib
```

Then run:

```bash
python3 plot.py
```

## Project Structure

```text
lwr_gudunov_solver/
├── main.cpp          # Simulation driver and grid-refinement experiments
├── solver.hpp        # LWR flux, Godunov interface flux, and numerical update
├── plot.py           # Space-time density visualization
├── results/
│   ├── density.csv   # Exported density history
│   └── xt_density.png # Generated visualization
└── README.md
```

## Technologies

- **C++** — Numerical solver and simulation
- **Python** — Visualization and data processing
- **NumPy** — Density data handling
- **Matplotlib** — Space-time density visualization

## Background

This implementation was developed as part of a mathematics capstone project investigating queue dissipation at a signalized intersection. The project combined analytical techniques for hyperbolic conservation laws—including characteristics, self-similar rarefaction waves, and the Rankine–Hugoniot condition—with a numerical finite-volume implementation.

The numerical solver provides a computational means of examining the traffic-flow model and comparing numerical behavior against its analytical solution.
