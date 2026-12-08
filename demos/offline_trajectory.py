"""
Offline demo: record the Isaac Sim run, then simulate several radar frames in
one sim_radar call with per-sample motion interpolated from the recording.

Uses the same scene as online_moving_vehicle.py, so the two can be compared.

    OMNI_KIT_ACCEPT_EULA=YES uv run python demos/offline_trajectory.py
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
parser.add_argument("--duration", type=float, default=1.1, help="simulated time to record (s)")
parser.add_argument("--frames", default="0.1,0.5,1.0", help="radar frame start times (s)")
parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
args = parser.parse_args()

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

from radarsimpy import sim_radar  # noqa: E402
from radarsimpy.isaac_kit import IsaacScene, TrajectoryRecorder  # noqa: E402


def main():
    stage = omni.usd.get_context().get_stage()
    common.build_stage(stage)
    simulation_app.update()

    scene = IsaacScene(stage)
    scene.add_target("/World/car", permittivity="PEC")
    scene.set_radar_mount("/World/radar")

    recorder = TrajectoryRecorder(scene)
    recorder.attach()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    while recorder.sim_time < args.duration and simulation_app.is_running():
        simulation_app.update()
    timeline.stop()
    recorder.close()
    print(f"recorded {len(recorder.times)} states over {recorder.times[-1]:.2f} s")

    frame_times = [float(t) for t in args.frames.split(",")]
    tx, rx = common.make_radar_config()
    radar, targets = recorder.to_simulation(tx, rx, frame_time=frame_times)
    start = time.perf_counter()
    data = sim_radar(radar, targets, device=args.device)
    print(f"sim_radar for {len(frame_times)} frames: {time.perf_counter() - start:.2f} s")

    common.OUT_DIR.mkdir(exist_ok=True)
    n_rx = rx.rxchannel_prop["size"]
    for idx, frame_time in enumerate(frame_times):
        baseband = data["baseband"][idx * n_rx:(idx + 1) * n_rx]
        rd_db = common.range_doppler(baseband)
        peak_range, peak_velocity = common.peak(rd_db)
        print(f"t = {frame_time:.2f} s: peak at {peak_range:.2f} m, {peak_velocity:.2f} m/s")
        common.save_plot(rd_db, f"Offline, t = {frame_time:.2f} s",
                         common.OUT_DIR / f"offline_rd_{frame_time:.2f}.png")
    np.savez_compressed(common.OUT_DIR / "offline_frames.npz",
                        frame_times=np.array(frame_times), baseband=data["baseband"])


try:
    main()
finally:
    simulation_app.close()
