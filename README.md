# Optimization and Simulation of a Cart–Pendulum System (MATLAB)

This project solves an optimal control problem for a classic cart–pendulum
system using `fmincon` (SQP), simulates the dynamics with `ode45`, and
produces publication-quality figures:

- **States** (`fig_states.png`)
- **Control Input** (`fig_control_input.png`)
- **Pendulum Trajectory** (`fig_pendulum_trajectory.png`)

## Requirements
- MATLAB R2020b+ (tested on newer versions)
- Optimization Toolbox (for `fmincon`)

## Quick Start
```matlab
% From the repo root:
addpath(genpath('src'));
addpath('examples');

run_demo  % runs the optimization, simulation, and saves figures to /figures
```

## Project Structure
```
examples/figures/                         % generated outputs
src/systemOptimization.m         % main workflow (optimize → simulate → plot)

```

## Figure Names
1. `fig_states.png` – state trajectories
2. `fig_control_input.png` – control input u(t)
3. `fig_pendulum_trajectory.png` – pendulum tip path + initial/final + target

## Notes
- The demo runs **without** the terminal velocity constraint by default.
- To enforce zero tip velocity at the end, enable the constraint in `systemOptimization.m`.
