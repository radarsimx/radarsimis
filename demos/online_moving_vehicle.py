"""
Online demo: RadarSimPy simulates one radar frame per 0.1 s of Isaac Sim time.

A box car with a rigid body drives towards a static radar while turning. Each
radar frame captures the car's pose and physics velocities and runs sim_radar.

    OMNI_KIT_ACCEPT_EULA=YES uv run python demos/online_moving_vehicle.py
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import common  # noqa: E402

common.require_radarsimpy()
common.require_eula()

from isaacsim import SimulationApp  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--frames", type=int, default=10, help="radar frames to simulate")
parser.add_argument("--period", type=float, default=0.1, help="radar frame period (s)")
parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
parser.add_argument("--gui", action="store_true", help="show the Isaac Sim window")
parser.add_argument(
    "--hold", action="store_true", help="with --gui, keep the window open after the run until closed"
)
parser.add_argument(
    "--density", type=float, default=1.0,
    help="ray density in rays per wavelength; lower is faster (0.25 is about 15x faster)",
)
args = parser.parse_args()

simulation_app = SimulationApp({"headless": not args.gui})

# Isaac Sim modules are importable only after SimulationApp starts.
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

import radarsimpy  # noqa: E402
from radarsimpy.simulator import gpu_available  # noqa: E402
from radarsimpy.isaac_kit import IsaacRadarSensor, IsaacScene  # noqa: E402


def main():
    stage = omni.usd.get_context().get_stage()
    common.build_stage(stage)
    if args.gui:
        camera_path = common.add_viewport_visuals(stage)
    simulation_app.update()
    if args.gui:
        common.use_viewport_camera(camera_path)

    print(f"radarsimpy {radarsimpy.__version__}, GPU available: {gpu_available()}")

    scene = IsaacScene(stage)
    scene.add_target("/World/car", permittivity="PEC")
    scene.set_radar_mount("/World/radar")
    print(f"pose source: {type(scene.pose_source).__name__}, "
          f"car mesh: {len(scene.targets[0]['model']['cells'])} triangles")

    tx, rx = common.make_radar_config()
    sensor = IsaacRadarSensor(
        tx, rx, scene, frame_period=args.period, device=args.device, density=args.density
    )
    sensor.attach()

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    start = time.perf_counter()
    while len(sensor.frames) < args.frames and simulation_app.is_running():
        simulation_app.update()
    wall = time.perf_counter() - start
    timeline.stop()
    sensor.close()

    common.OUT_DIR.mkdir(exist_ok=True)
    print(f"\n{'t (s)':>6} {'car x (m)':>9} {'v_x (m/s)':>9} {'yaw rate':>9} "
          f"{'peak R (m)':>10} {'peak v (m/s)':>12} {'sim (s)':>8}")
    for frame, stats in zip(sensor.frames, sensor.stats):
        location, _, velocity, omega = frame["snapshot"]["targets"][0]
        rd_db = common.range_doppler(frame["baseband"])
        peak_range, peak_velocity = common.peak(rd_db)
        print(f"{frame['time']:6.2f} {location[0]:9.2f} {velocity[0]:9.2f} "
              f"{np.degrees(omega[2]):9.2f} {peak_range:10.2f} {peak_velocity:12.2f} "
              f"{stats['simulate_s']:8.3f}")

    last = sensor.frames[-1]
    rd_db = common.range_doppler(last["baseband"])
    common.save_plot(rd_db, f"Online, t = {last['time']:.2f} s", common.OUT_DIR / "online_rd.png")
    np.savez_compressed(
        common.OUT_DIR / "online_frames.npz",
        times=np.array([f["time"] for f in sensor.frames]),
        baseband=np.stack([f["baseband"] for f in sensor.frames]),
        car_location=np.stack([f["snapshot"]["targets"][0][0] for f in sensor.frames]),
        car_velocity=np.stack([f["snapshot"]["targets"][0][2] for f in sensor.frames]),
    )
    mean_sim = np.mean([s["simulate_s"] for s in sensor.stats])
    print(f"\n{len(sensor.frames)} frames in {wall:.1f} s wall time, "
          f"{mean_sim * 1e3:.0f} ms per sim_radar call. Output in {common.OUT_DIR}")

    if args.gui and args.hold:
        print("Holding the window open; close it to exit.")
        while simulation_app.is_running():
            simulation_app.update()


try:
    main()
finally:
    simulation_app.close()
