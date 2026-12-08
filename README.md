# RadarSimPy for NVIDIA Isaac Sim

Examples for running [RadarSimPy](https://github.com/radarsimx/radarsimpy)'s
raw baseband radar simulation on scenes driven by
[NVIDIA Isaac Sim](https://developer.nvidia.com/isaac/sim) physics.

Isaac Sim moves the scene; RadarSimPy computes what the radar receives. Isaac
Sim's own RTX Radar outputs processed detections. RadarSimPy outputs the ADC
(baseband) samples, so you can run your own range-Doppler, CFAR and angle
processing on them.

The integration itself is the `radarsimpy.isaac_kit` module, part of
RadarSimPy. Its API is documented in the
[RadarSimPy Isaac Sim guide](https://radarsimx.github.io/radarsimpy/user_guide/isaac_sim.html).
This repository is a ready-to-run environment plus three demos.

![Highway demo in Isaac Sim](docs/images/highway_view.png)

- [Requirements](#requirements)
- [Setup](#setup)
- [Run the demos](#run-the-demos)
- [How the demos work](#how-the-demos-work)
- [Use your own scene](#use-your-own-scene)
- [Troubleshooting](#troubleshooting)

## Requirements

| | |
|---|---|
| OS | Linux x86_64 |
| GPU | NVIDIA RTX GPU with a driver supported by Isaac Sim 6.2 |
| Disk | About 25 GB for the Python environment |
| Tools | [uv](https://docs.astral.sh/uv/getting-started/installation/), git |
| Isaac Sim | 6.2, installed from pip by `uv sync` |
| RadarSimPy | A version with `radarsimpy.isaac_kit` (released after 15.6.0; until then, build from source), **Linux x86_64 build for Python 3.12** |

Isaac Sim 6.x runs Python 3.12, so RadarSimPy must be the Python 3.12 build.
The Linux package (`CPU_GPU`) runs the radar simulation on the GPU when one is
usable and falls back to the CPU otherwise.

## Setup

### 1. Get this repository and the Isaac Sim environment

```bash
git clone https://github.com/radarsimx/radarsimis.git
cd radarsimis
uv sync
```

`uv sync` creates `.venv/` with Python 3.12, Isaac Sim 6.2 (from NVIDIA's pip
index), PyTorch for CUDA 13, and RadarSimPy's dependencies (`scipy`,
`trimesh`) plus `matplotlib` for the plots. The first run downloads about
23 GB and can take a while.

### 2. Add the RadarSimPy module

RadarSimPy is not installed with pip. It is a compiled folder, `radarsimpy/`,
that goes into your project. `scripts/setup_radarsimpy.py` puts it in place,
checks it is the right build and imports it. The folder is git-ignored.

**From a pre-built download.** Download the Linux x86_64 Python 3.12 module
from [radarsimx.com](https://radarsimx.com/product/radarsimpy/), extract it,
then:

```bash
uv run python scripts/setup_radarsimpy.py ~/Downloads/radarsimpy
```

**From a source build.** Build RadarSimPy with Python 3.12 (see its
[build guide](https://radarsimx.github.io/radarsimpy/user_guide/build.html)),
then link it so later rebuilds are picked up without running the script again:

```bash
uv run python scripts/setup_radarsimpy.py --link ~/src/radarsimpy
```

The path can be the `radarsimpy/` folder itself or the folder that contains
it. Use `--force` to replace a module you set up before. On success you see:

```text
Copied /home/you/Downloads/radarsimpy -> /home/you/radarsimis/radarsimpy
RadarSimPy 15.6.0 with isaac_kit, GPU available: True
```

### 3. Accept the Isaac Sim EULA

Isaac Sim asks you to accept the NVIDIA Isaac Sim EULA on first run. Once you have read and accepted it, set this in your shell (the
demos stop with a message if it is missing):

```bash
export OMNI_KIT_ACCEPT_EULA=YES
```

## Run the demos

| Demo | Scene | Mode | Time per frame* |
|---|---|---|---|
| [`highway_traffic.py`](demos/highway_traffic.py) | Radar on a moving car; four real vehicle models around it | Online | ~3 s |
| [`online_moving_vehicle.py`](demos/online_moving_vehicle.py) | Static radar; one box-shaped car | Online | ~3 s |
| [`offline_trajectory.py`](demos/offline_trajectory.py) | Same box-shaped car | Offline | ~9 s for 3 frames in one call |

\* `sim_radar` on an RTX 5080 with the default options.

### Highway traffic: a forward-looking radar on a moving car

The ego car (a sports car) drives at 15 m/s with a 77 GHz radar on its front
bumper. Around it, Isaac Sim's physics moves:

| Vehicle | Where | Speed | Seen by the radar as |
|---|---|---|---|
| Pickup | Ahead, same lane, 27 m | 10 m/s | Closing at 5 m/s |
| Motorcycle | Passing lane, 15 m | 20 m/s | Pulling away at 5 m/s |
| Box truck | Oncoming lane, 70 m | 15 m/s towards you | Closing at 30 m/s |
| Tanker | Parked on the shoulder, 55 m | 0 | Closing at 15 m/s (the ego speed) |

The vehicles are real STL meshes (13k to 250k triangles each, in
[`assets/models/`](assets/models/README.md)). This waveform covers 150 m and
±32 m/s with 0.3 m range bins. The ego car carries the radar and is not a
target itself.

```bash
uv run python demos/highway_traffic.py
```

```text
 t (s) ego x (m)     pickup R/v motorcycle R/v      truck R/v     tanker R/v  sim (s)
  0.02      3.40   21.4/  -5.0     11.4/  +4.8     61.4/ -29.8     40.0/ -14.9       3.15
  0.10      4.65   21.0/  -5.0     11.8/  +4.8     58.9/ -29.8     38.8/ -14.9       3.13
...
  0.90     16.65   17.0/  -5.0     15.7/  +4.9     35.2/ -29.4     26.9/ -14.8       2.40
```

Each column is the ground truth for one vehicle: range (m) and radial velocity
(m/s, + receding) of its point nearest the radar. The same values are drawn as
circles on the range-Doppler map. The returns sit on them; long vehicles such
as the tanker spread over several meters of range.

![Range-Doppler map of the highway demo with ground-truth markers](docs/images/highway_rd.png)

| Option | Default | Meaning |
|---|---|---|
| `--frames N` | 10 | Radar frames to simulate |
| `--period S` | 0.1 | Radar frame period (s) |
| `--device` | gpu | `gpu`, `cpu` or `auto` |
| `--density D` | 0.25 | Ray density (rays per wavelength). 1.0 is about 10x slower |
| `--gui` | off | Show the Isaac Sim window, with a camera following the ego car |
| `--hold` | off | With `--gui`, keep the window open after the run until you close it |
| `--screenshot` | off | Save the camera view to `out/highway_view.png` (also works headless) |

Files:

- `out/highway_rd.png`: range-Doppler map of the last frame, with ground-truth markers.
- `out/highway_frames.npz`: `times` (frames,), `baseband` (frames, Rx,
  chirps, samples), `target_names` and `truth` (frames, targets, 2: range and
  radial velocity).

To change the traffic, edit `VEHICLES` near the top of the script: each entry
has a model file, a position, a heading and a speed.

### A single moving car

The other two demos use a simpler scene: a box car (a rigid body) starts 30 m in front
of a static 77 GHz FMCW radar (1 Tx, 4 Rx, 1 GHz sweep, 128 chirps), drives
towards it at 5 m/s and turns at 10 deg/s. Gravity is off so the car keeps a
constant velocity. Results go to `out/`.

#### Online: one simulation per radar frame

The radar fires every `--period` seconds of Isaac Sim time. Each frame takes
the car's pose and physics velocities at that moment and runs one
`sim_radar` call while Isaac Sim is running.

```bash
uv run python demos/online_moving_vehicle.py --frames 10
```

Output (times depend on your GPU):

```text
radarsimpy 15.6.0, GPU available: True
pose source: IsaacPoseSource, car mesh: 24 triangles

 t (s) car x (m) v_x (m/s)  yaw rate peak R (m) peak v (m/s)  sim (s)
  0.02     29.83     -5.00      9.98      27.75        -5.07    2.900
  0.10     29.42     -5.00      9.93      27.45        -5.07    2.739
  0.20     28.92     -5.00      9.88      26.85        -5.07    2.814
...
```

The peak range is about 2 m less than the car's center (the front face of a
4 m car), and the peak velocity is the car's -5 m/s, quantized to the Doppler
bin.

| Option | Default | Meaning |
|---|---|---|
| `--frames N` | 10 | Radar frames to simulate |
| `--period S` | 0.1 | Radar frame period (s) |
| `--device` | gpu | `gpu`, `cpu` or `auto` |
| `--density D` | 1.0 | Ray density (rays per wavelength). Lower is faster: 0.25 is about 15x faster |
| `--gui` | off | Show the Isaac Sim window with lights, a ground plane and a camera |
| `--hold` | off | With `--gui`, keep the window open after the run until you close it |

To watch the scene while it runs:

```bash
uv run python demos/online_moving_vehicle.py --frames 30 --gui --hold --density 0.25
```

Files:

- `out/online_rd.png`: range-Doppler map of the last frame.
- `out/online_frames.npz`: `times` (frames,), `baseband` (frames, Rx, chirps,
  samples), `car_location` and `car_velocity` (frames, 3).

#### Offline: record first, simulate afterwards

Records the car's state at every physics step, then simulates several radar
frames in one `sim_radar` call. The recorded motion is interpolated at every
ADC sample, so motion within a frame follows the recorded path instead of a
straight line.

```bash
uv run python demos/offline_trajectory.py
```

```text
recorded 66 states over 1.10 s
sim_radar for 3 frames: 9.14 s
t = 0.10 s: peak at 27.45 m, -5.07 m/s
t = 0.50 s: peak at 25.35 m, -5.07 m/s
t = 1.00 s: peak at 22.80 m, -5.07 m/s
```

| Option | Default | Meaning |
|---|---|---|
| `--duration S` | 1.1 | Simulated time to record (s). Must cover the last frame |
| `--frames T1,T2,...` | 0.1,0.5,1.0 | Radar frame start times (s) |
| `--device` | gpu | `gpu`, `cpu` or `auto` |

Files: `out/offline_rd_<t>.png` for each frame, and `out/offline_frames.npz`
with `frame_times` and `baseband` (frames × Rx, chirps, samples).

**Online or offline?** Use online when something reacts to the radar during
the run (a controller, a closed loop, streaming to another process). Use
offline when you only need the data afterwards: it is more accurate within
each frame and you can choose the frame times after recording.

## How the demos work

[`demos/online_moving_vehicle.py`](demos/online_moving_vehicle.py) is the
shortest place to start. The steps are:

```python
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": True})   # start Isaac Sim first

import omni.timeline, omni.usd
from radarsimpy import Transmitter, Receiver
from radarsimpy.isaac_kit import IsaacScene, IsaacRadarSensor

stage = omni.usd.get_context().get_stage()
common.build_stage(stage)              # car with a rigid body, radar prim

# 1. Tell RadarSimPy which prims are radar targets and where the radar is.
scene = IsaacScene(stage)
scene.add_target("/World/car", permittivity="PEC")
scene.set_radar_mount("/World/radar")  # radar looks along the prim's +X

# 2. Create the sensor and attach it BEFORE pressing play.
tx, rx = common.make_radar_config()    # ordinary RadarSimPy Transmitter/Receiver
sensor = IsaacRadarSensor(tx, rx, scene, frame_period=0.1, device="gpu")
sensor.attach()                        # physics post-step callback

# 3. Run Isaac Sim. A frame is simulated each time one is due.
omni.timeline.get_timeline_interface().play()
while len(sensor.frames) < 10:
    simulation_app.update()
sensor.close()

baseband = sensor.frames[-1]["baseband"]   # (Rx, chirps, samples)
```

The offline demo replaces the sensor with a recorder:

```python
from radarsimpy import sim_radar
from radarsimpy.isaac_kit import TrajectoryRecorder

recorder = TrajectoryRecorder(scene)
recorder.attach()
# ... play and step until recorder.sim_time covers the frames ...
recorder.close()

radar, targets = recorder.to_simulation(tx, rx, frame_time=[0.1, 0.5, 1.0])
data = sim_radar(radar, targets, device="gpu")
```

[`demos/common.py`](demos/common.py) holds the radar parameters, the box-car
scene and the range-Doppler processing shared by the demos.

The highway demo adds two things on top:

- **STL meshes as USD prims.** `add_mesh()` loads an STL with `trimesh` and
  writes it as a `UsdGeom.Mesh`. `IsaacScene.add_target()` then reads the
  mesh back from the stage, so any mesh Isaac Sim can show can be a radar
  target.
- **A radar on a moving vehicle.** `set_radar_mount("/World/ego",
  offset_location=(2.9, 0, 0.6))` puts the radar on the ego car's bumper. The
  radar's position and velocity follow the ego car's rigid body every frame.
  The vehicles are rigid bodies without colliders, so they keep their speed
  and never touch.

## Use your own scene

- **Start from the highway demo** to use mesh models: put STL files in
  `assets/models/` and list them in `VEHICLES`.
- **Load a USD file** instead of building the stage in code:
  `omni.usd.get_context().open_stage("my_scene.usd")`, then
  `simulation_app.update()` before creating `IsaacScene`.
- **Targets.** Call `scene.add_target(path, ...)` for each object the radar
  should see. A prim and its children become one rigid target. Keyword
  arguments such as `permittivity`, `density` or `skip_diffusion` are passed to
  RadarSimPy. Parts that move on their own (wheels, rotors, doors) need to be
  separate targets.
- **Geometry.** `Mesh`, `Cube` and `Sphere` prims are read; convert other
  shapes to meshes. Invisible prims and `guide`/`proxy` prims are skipped.
- **Radar mount.** Put the radar on any prim, for example an ego vehicle:
  `scene.set_radar_mount("/World/ego", offset_location=(2.0, 0, 0.5))`. The
  radar looks along the mount's +X axis; `offset_rotation` (deg) turns it.
- **Units and up axis.** Y-up stages and stages not in meters are converted
  automatically.
- **Speed.** Ray tracing time grows with the visible surface area and the ray
  `density`, more than with the triangle count. Lower `density`, fewer chirps or a longer frame period all help.
  `device="gpu"` needs a GPU that RadarSimPy can use (`gpu_available()`).

See the [RadarSimPy Isaac Sim guide](https://radarsimx.github.io/radarsimpy/user_guide/isaac_sim.html)
for all conventions and the full API.

## Troubleshooting

**`Isaac Sim needs its EULA accepted`** — set `OMNI_KIT_ACCEPT_EULA=YES`
after reading the EULA (step 3).

**`No RadarSimPy module in ...`** — run `scripts/setup_radarsimpy.py` (step 2).

**`... is not a Linux x86_64 Python 3.12 build`** — the module's
`simulator.cpython-3XX-...so` must say `312`. Download the Python 3.12
package, or rebuild RadarSimPy with Python 3.12.

**`has no isaac_kit`** — your RadarSimPy predates Isaac Sim support. Use a
newer release, or build RadarSimPy from source.

**`pxr` import errors or crashes at startup** — `usd-core` was installed into
this environment. Isaac Sim ships its own `pxr`; remove it with
`uv pip uninstall usd-core`.

**`GPU available: False`, or errors with `--device gpu`** — RadarSimPy cannot
use the GPU (a CPU-only source build, no NVIDIA driver, or a GPU older than the
module supports). Use `--device cpu` or `--device auto`.

**The target does not move (zero Doppler)** — `attach()` was called after the
timeline started playing. In Isaac Sim 6.2, creating the physics view while
the simulation runs resets rigid-body velocities. Attach first, then play.

**The first run is slow** — Isaac Sim builds its shader and extension caches
on first launch. Later runs start in about 10 s.

**A `ucode.elf` file appears in the working directory** — Isaac Sim writes it;
it is git-ignored and safe to delete.

