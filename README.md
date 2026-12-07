# radarsimis

Isaac Sim 6.2 workspace for RadarSimPy. It runs RadarSimPy's raw baseband
radar simulation on scenes driven by Isaac Sim's physics, using
`radarsimpy.isaac_kit`.

## Setup

1. Install Isaac Sim and its dependencies (Python 3.12, about 23 GB):

   ```bash
   uv sync
   ```

2. Build RadarSimPy in its own repository (`~/Workspace/radarsimpy`), then link
   the built package into this environment:

   ```bash
   uv run python scripts/link_radarsimpy.py
   ```

   The link points at the build output, so later rebuilds are picked up
   automatically. Don't install `usd-core` here: Isaac Sim ships its own `pxr`.

3. Isaac Sim asks you to accept the NVIDIA Isaac Sim EULA on first run. Once
   you have read and accepted it, set `OMNI_KIT_ACCEPT_EULA=YES` when running.

## Demos

Both demos use the same scene: a box car with a rigid body starts 30 m in
front of a static 77 GHz FMCW radar, drives towards it at 5 m/s and turns at
10 deg/s. Results (range-Doppler PNGs and `.npz` baseband) go to `out/`.

**Online.** One `sim_radar` call per radar frame during the Isaac Sim run:

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run python demos/online_moving_vehicle.py --frames 10
```

**Offline.** Records the run, then simulates several frames in one call:

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run python demos/offline_trajectory.py
```

Options: `--device gpu|cpu|auto`. The online demo also takes `--gui` to show
the Isaac Sim window (with lights, a ground plane and a camera on the car),
`--hold` to keep that window open after the run, and `--density` to set the ray
density (default 1; 0.25 runs at a few frames per second):

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run python demos/online_moving_vehicle.py --frames 30 --gui --hold --density 0.25
```
