"""
Highway demo: a forward-looking radar on a moving car, with real vehicle models.

The ego car (a sports car) drives along +X at 15 m/s with a 77 GHz FMCW radar on
its front bumper. Around it, all driven by Isaac Sim physics:

- a pickup ahead in the same lane, slower (closing at 5 m/s)
- a motorcycle overtaking in the passing lane (pulling away at 5 m/s)
- a box truck in the oncoming lane (closing at 30 m/s)
- a tanker parked on the shoulder (static, closing at the ego speed)

Each radar frame is simulated online with sim_radar. The range-Doppler map of
the last frame is saved with ground-truth markers at each vehicle's nearest
point to the radar.

    OMNI_KIT_ACCEPT_EULA=YES uv run python demos/highway_traffic.py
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

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--frames", type=int, default=10, help="radar frames to simulate")
parser.add_argument("--period", type=float, default=0.1, help="radar frame period (s)")
parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
parser.add_argument(
    "--density", type=float, default=0.25,
    help="ray density in rays per wavelength; 1.0 is about 10x slower than the default",
)
parser.add_argument("--gui", action="store_true", help="show the Isaac Sim window")
parser.add_argument(
    "--hold", action="store_true", help="with --gui, keep the window open after the run until closed"
)
parser.add_argument(
    "--screenshot", action="store_true",
    help="save the chase-camera view after the run to out/highway_view.png (works headless)",
)
args = parser.parse_args()

simulation_app = SimulationApp({"headless": not args.gui})

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

import radarsimpy  # noqa: E402
from radarsimpy.isaac_kit import IsaacRadarSensor, IsaacScene  # noqa: E402
from radarsimpy.simulator import gpu_available  # noqa: E402

MODELS = common.PROJECT / "assets" / "models"

# Longer range and wider velocity span than the simple demos: 0.3 m range
# bins up to 150 m, +/-32 m/s unambiguous velocity, 0.5 m/s velocity bins.
WAVEFORM = {
    "fc": 77e9, "bandwidth": 500e6, "chirp_time": 25e-6,
    "prp": 30e-6, "pulses": 128, "fs": 20e6,
}

EGO_SPEED = 15.0
# Radar on the ego car's front bumper (the model's nose is at x = 2.7 m).
RADAR_OFFSET = (2.9, 0.0, 0.6)

# Lanes (y): ego lane 0, passing lane 3.5, oncoming lane 8, shoulder -4.5.
# Vehicle models face +X. yaw in degrees; speed in m/s along the heading;
# speed None means a static prim with no rigid body.
VEHICLES = [
    {"name": "pickup", "model": "ford_raptor.stl", "xy": (27.0, 0.0), "yaw": 0.0,
     "speed": 10.0, "mass": 2500.0, "color": (0.15, 0.35, 0.75)},
    {"name": "motorcycle", "model": "honda_cb400.stl", "xy": (15.0, 3.5), "yaw": 0.0,
     "speed": 20.0, "mass": 250.0, "color": (0.85, 0.75, 0.1)},
    {"name": "truck", "model": "scania_truck.stl", "xy": (70.0, 8.0), "yaw": 180.0,
     "speed": 15.0, "mass": 12000.0, "color": (0.9, 0.9, 0.9)},
    {"name": "tanker", "model": "gasoline_tanker.stl", "xy": (55.0, -4.5), "yaw": 0.0,
     "speed": None, "mass": None, "color": (0.6, 0.6, 0.62)},
]
EGO = {"model": "lamborgini_aventador.stl", "color": (0.8, 0.1, 0.05), "mass": 1600.0}


def add_mesh(stage, path, stl_path, color):
    """Add an STL file as a UsdGeom.Mesh prim (the STL is in meters, Z-up)"""
    import trimesh
    from pxr import UsdGeom, Vt

    mesh_data = trimesh.load(stl_path, force="mesh")
    faces = np.asarray(mesh_data.faces, dtype=np.int32)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(mesh_data.vertices, dtype=np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.reshape(-1)))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([color])
    return mesh


def add_vehicle(stage, path, stl_name, xy, yaw_deg, speed, mass, color):
    """
    A vehicle prim at ``xy`` with its mesh as a child. With ``speed``, it is a
    rigid body moving along its heading (no colliders: nothing here touches).
    """
    from pxr import Gf, UsdGeom, UsdPhysics

    xform = UsdGeom.Xform.Define(stage, path)
    api = UsdGeom.XformCommonAPI(xform)
    api.SetTranslate(Gf.Vec3d(xy[0], xy[1], 0.0))
    api.SetRotate(Gf.Vec3f(0.0, 0.0, yaw_deg))
    add_mesh(stage, f"{path}/body", MODELS / stl_name, color)

    if speed is not None:
        heading = np.radians(yaw_deg)
        rigid = UsdPhysics.RigidBodyAPI.Apply(xform.GetPrim())
        rigid.CreateVelocityAttr(Gf.Vec3f(speed * np.cos(heading), speed * np.sin(heading), 0.0))
        rigid.CreateAngularVelocityAttr(Gf.Vec3f(0.0, 0.0, 0.0))
        mass_api = UsdPhysics.MassAPI.Apply(xform.GetPrim())
        mass_api.CreateMassAttr(mass)
        # Without colliders PhysX cannot derive inertia, so give a plausible one.
        mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(mass, mass * 3, mass * 3))
        mass_api.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.7))
    return xform


def add_quad(stage, path, x0, x1, y0, y1, z, color):
    """A flat rectangle, for the road and its markings (not radar targets)"""
    from pxr import UsdGeom

    quad = UsdGeom.Mesh.Define(stage, path)
    quad.CreatePointsAttr([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)])
    quad.CreateFaceVertexCountsAttr([4])
    quad.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    quad.CreateDisplayColorAttr([color])


def build_highway(stage):
    """Physics scene without gravity, the ego car, the traffic and the road"""
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    physics = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    physics.CreateGravityMagnitudeAttr(0.0)  # constant velocities, no road contact

    add_vehicle(stage, "/World/ego", EGO["model"], (0.0, 0.0), 0.0, EGO_SPEED, EGO["mass"], EGO["color"])
    for vehicle in VEHICLES:
        add_vehicle(stage, f"/World/{vehicle['name']}", vehicle["model"], vehicle["xy"],
                    vehicle["yaw"], vehicle["speed"], vehicle["mass"], vehicle["color"])

    # Road surface and lane markings: visual only, not registered as targets.
    add_quad(stage, "/World/road/asphalt", -50, 250, -7.0, 11.0, -0.01, (0.18, 0.18, 0.2))
    add_quad(stage, "/World/road/verge", -50, 250, -40, 40, -0.02, (0.25, 0.35, 0.2))
    for idx, y in enumerate((-2.0, 5.25, 10.0)):
        add_quad(stage, f"/World/road/edge_{idx}", -50, 250, y - 0.08, y + 0.08, 0.0, (0.95, 0.95, 0.95))
    for idx, x in enumerate(range(-50, 250, 12)):
        add_quad(stage, f"/World/road/dash_{idx}", x, x + 4, 1.67, 1.83, 0.0, (0.95, 0.95, 0.95))

    sun = UsdLux.DistantLight.Define(stage, "/World/sun")
    sun.CreateIntensityAttr(3000.0)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-40.0, 20.0, 0.0))
    UsdLux.DomeLight.Define(stage, "/World/sky").CreateIntensityAttr(600.0)


def add_chase_camera(stage):
    """A camera riding behind and above the ego car"""
    from pxr import Gf, UsdGeom

    camera_path = "/World/ego/chase_camera"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    camera.CreateFocalLengthAttr(18.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.1, 1000.0))
    eye, target = Gf.Vec3d(-10.0, -1.5, 4.5), Gf.Vec3d(30.0, 2.0, 0.5)
    view = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1))
    camera.AddTransformOp().Set(view.GetInverse())
    return camera_path


def ground_truth(scene, snapshot):
    """
    Range (m) and radial velocity (m/s, + receding) of each target's point
    nearest to the radar, from the snapshot the frame was simulated with
    """
    from scipy.spatial.transform import Rotation

    radar_location, _, radar_velocity, _ = snapshot["radar"]
    truth = []
    for entry, (location, quat, velocity, omega) in zip(scene.targets, snapshot["targets"]):
        offsets = Rotation.from_quat(quat).apply(entry["model"]["points"])
        relative = location + offsets - radar_location
        nearest = int(np.argmin(np.linalg.norm(relative, axis=1)))
        rng = float(np.linalg.norm(relative[nearest]))
        point_velocity = velocity + np.cross(omega, offsets[nearest])
        radial = float(np.dot(point_velocity - radar_velocity, relative[nearest] / rng))
        truth.append((entry["path"].rsplit("/", 1)[-1], rng, radial))
    return truth


def save_view(path):
    """Render the active viewport to a PNG"""
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

    for _ in range(20):  # let the renderer settle (textures, lighting)
        simulation_app.update()
    capture_viewport_to_file(get_active_viewport(), str(path))
    for _ in range(10):  # the capture is written on a later frame
        simulation_app.update()
    print(f"Saved the view to {path}")


def main():
    stage = omni.usd.get_context().get_stage()
    build_highway(stage)
    use_camera = args.gui or args.screenshot
    if use_camera:
        camera_path = add_chase_camera(stage)
    simulation_app.update()
    if use_camera:
        common.use_viewport_camera(camera_path, hide_guides=True)

    print(f"radarsimpy {radarsimpy.__version__}, GPU available: {gpu_available()}")

    scene = IsaacScene(stage)
    for vehicle in VEHICLES:
        scene.add_target(f"/World/{vehicle['name']}", permittivity="PEC")
    # The ego car carries the radar and is not a target itself.
    scene.set_radar_mount("/World/ego", offset_location=RADAR_OFFSET)
    for entry in scene.targets:
        print(f"  target {entry['path']}: {len(entry['model']['cells'])} triangles")

    tx, rx = common.make_radar_config(WAVEFORM)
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
    names = [entry["path"].rsplit("/", 1)[-1] for entry in scene.targets]
    print(f"\n{'t (s)':>6} {'ego x (m)':>9} " + " ".join(f"{n + ' R/v':>14}" for n in names)
          + f" {'sim (s)':>8}")
    for frame, stats in zip(sensor.frames, sensor.stats):
        truth = ground_truth(scene, frame["snapshot"])
        cells = " ".join(f"{rng:6.1f}/{vel:+6.1f}  " for _, rng, vel in truth)
        print(f"{frame['time']:6.2f} {frame['snapshot']['radar'][0][0]:9.2f} {cells} "
              f"{stats['simulate_s']:8.2f}")

    last = sensor.frames[-1]
    rd_db = common.range_doppler(last["baseband"])
    common.save_plot(
        rd_db, f"Highway, t = {last['time']:.2f} s", common.OUT_DIR / "highway_rd.png",
        waveform=WAVEFORM, max_range=100.0, markers=ground_truth(scene, last["snapshot"]),
    )
    np.savez_compressed(
        common.OUT_DIR / "highway_frames.npz",
        times=np.array([f["time"] for f in sensor.frames]),
        baseband=np.stack([f["baseband"] for f in sensor.frames]),
        target_names=np.array(names),
        truth=np.array([[t[1:] for t in ground_truth(scene, f["snapshot"])] for f in sensor.frames]),
    )
    mean_sim = np.mean([s["simulate_s"] for s in sensor.stats])
    print(f"\n{len(sensor.frames)} frames in {wall:.1f} s wall time, "
          f"{mean_sim:.2f} s per sim_radar call. Output in {common.OUT_DIR}")

    if args.screenshot:
        save_view(common.OUT_DIR / "highway_view.png")

    if args.gui and args.hold:
        print("Holding the window open; close it to exit.")
        while simulation_app.is_running():
            simulation_app.update()


try:
    main()
finally:
    simulation_app.close()
