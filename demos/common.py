"""Shared radar configuration, Isaac Sim scene setup and plotting for the demos."""

import os
import sys
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parent.parent
OUT_DIR = PROJECT / "out"

# The compiled RadarSimPy module lives in the project folder as radarsimpy/
# (see scripts/setup_radarsimpy.py), so put the project folder on the path.
sys.path.insert(0, str(PROJECT))

# 77 GHz FMCW: 1 GHz sweep (0.15 m range bins), 75 m max range,
# 128 chirps at 60 us (about +/-16 m/s unambiguous velocity).
FC = 77e9
BANDWIDTH = 1e9
CHIRP_TIME = 50e-6
PRP = 60e-6
PULSES = 128
FS = 10e6
WAVEFORM = {
    "fc": FC, "bandwidth": BANDWIDTH, "chirp_time": CHIRP_TIME,
    "prp": PRP, "pulses": PULSES, "fs": FS,
}

# Car: starts 30 m in front of the radar, drives towards it at 5 m/s while
# yawing at 10 deg/s. Gravity is off so it keeps a constant velocity.
CAR_START = (30.0, 0.0, 0.75)
CAR_VELOCITY = (-5.0, 0.0, 0.0)
CAR_YAW_RATE_DEG = 10.0
CAR_LENGTH = 4.0


def make_radar_config(waveform=None):
    """
    Transmitter and receiver: 1 Tx, 4 Rx at half-wavelength spacing

    :param dict waveform: FMCW parameters, keys as in ``WAVEFORM`` (the default)
    """
    from radarsimpy import Receiver, Transmitter

    w = waveform or WAVEFORM
    wavelength = 3e8 / w["fc"]
    tx = Transmitter(
        f=[w["fc"] - w["bandwidth"] / 2, w["fc"] + w["bandwidth"] / 2],
        t=w["chirp_time"],
        tx_power=15,
        prp=w["prp"],
        pulses=w["pulses"],
        channels=[{"location": (0, 0, 0)}],
    )
    rx = Receiver(
        fs=w["fs"],
        noise_figure=8,
        rf_gain=20,
        load_resistor=500,
        baseband_gain=30,
        channels=[{"location": (0, wavelength / 2 * idx, 0)} for idx in range(4)],
    )
    return tx, rx


def require_radarsimpy():
    """Stop unless the RadarSimPy module has been set up in the project"""
    if not (PROJECT / "radarsimpy" / "__init__.py").is_file():
        raise SystemExit(
            f"No RadarSimPy module in {PROJECT}. Set it up first:\n"
            "  uv run python scripts/setup_radarsimpy.py /path/to/radarsimpy"
        )


def require_eula():
    """Stop unless the user has accepted the Isaac Sim EULA via the environment"""
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").lower() not in ("yes", "y", "1"):
        raise SystemExit(
            "Isaac Sim needs its EULA accepted. Read it, then run with "
            "OMNI_KIT_ACCEPT_EULA=YES."
        )


def build_stage(stage):
    """
    Populate the Isaac Sim stage: physics scene without gravity, a two-box car
    with a rigid body, and an empty prim carrying the radar at the origin.
    """
    from pxr import Gf, UsdGeom, UsdPhysics

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    physics = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    physics.CreateGravityMagnitudeAttr(0.0)

    car = UsdGeom.Xform.Define(stage, "/World/car")
    car_api = UsdGeom.XformCommonAPI(car)
    car_api.SetTranslate(Gf.Vec3d(*CAR_START))

    body = UsdGeom.Cube.Define(stage, "/World/car/body")
    body.CreateSizeAttr(1.0)
    UsdGeom.XformCommonAPI(body).SetScale(Gf.Vec3f(CAR_LENGTH, 1.8, 0.8))
    cabin = UsdGeom.Cube.Define(stage, "/World/car/cabin")
    cabin.CreateSizeAttr(1.0)
    cabin_api = UsdGeom.XformCommonAPI(cabin)
    cabin_api.SetTranslate(Gf.Vec3d(-0.3, 0, 0.65))
    cabin_api.SetScale(Gf.Vec3f(2.0, 1.6, 0.5))

    rigid = UsdPhysics.RigidBodyAPI.Apply(car.GetPrim())
    rigid.CreateVelocityAttr(Gf.Vec3f(*CAR_VELOCITY))
    rigid.CreateAngularVelocityAttr(Gf.Vec3f(0, 0, CAR_YAW_RATE_DEG))  # deg/s in USD
    UsdPhysics.MassAPI.Apply(car.GetPrim()).CreateMassAttr(1500.0)
    for part in (body, cabin):
        UsdPhysics.CollisionAPI.Apply(part.GetPrim())

    UsdGeom.Xform.Define(stage, "/World/radar")


def add_viewport_visuals(stage):
    """
    Make the scene visible in the Isaac Sim window: lights, a ground plane and
    a camera looking down the road at the car. None of it is a radar target,
    since IsaacScene only simulates the prims passed to add_target.
    """
    from pxr import Gf, UsdGeom, UsdLux

    sun = UsdLux.DistantLight.Define(stage, "/World/sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-40.0, 20.0, 0.0))
    dome = UsdLux.DomeLight.Define(stage, "/World/sky")
    dome.CreateIntensityAttr(600.0)

    # Visual-only ground: no collision, and the car has gravity off anyway.
    ground = UsdGeom.Mesh.Define(stage, "/World/ground")
    half = 60.0
    ground.CreatePointsAttr([(-half, -half, 0), (half, -half, 0), (half, half, 0), (-half, half, 0)])
    ground.CreateFaceVertexCountsAttr([4])
    ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    ground.CreateDisplayColorAttr([(0.25, 0.27, 0.3)])

    # Radar marker at the origin, so the sensor is visible too.
    marker = UsdGeom.Cube.Define(stage, "/World/radar/marker")
    marker.CreateSizeAttr(0.3)
    marker.CreateDisplayColorAttr([(0.9, 0.2, 0.1)])

    # Camera behind and above the radar, looking at where the car drives.
    camera_path = "/World/view_camera"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    camera.CreateFocalLengthAttr(24.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.1, 1000.0))
    eye, target = Gf.Vec3d(-8.0, -12.0, 7.0), Gf.Vec3d(24.0, 0.0, 0.5)
    view = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1))
    camera.AddTransformOp().Set(view.GetInverse())
    return camera_path


def use_viewport_camera(camera_path, hide_guides=False):
    """
    Show the scene through the given camera in the active viewport, optionally
    without the editor's grid and world axes
    """
    import carb.settings
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        return
    viewport.camera_path = camera_path
    if hide_guides:
        settings = carb.settings.get_settings()
        for guide in ("grid", "axis"):
            settings.set(f"/persistent/app/viewport/{viewport.id}/guide/{guide}/visible", False)


def range_doppler(baseband):
    """Range-Doppler map (dB) of the first frame, summed non-coherently over Rx"""
    from radarsimpy.processing import range_doppler_fft

    rwin = np.hanning(baseband.shape[2])
    dwin = np.hanning(baseband.shape[1])
    rd = range_doppler_fft(baseband, rwin=rwin, dwin=dwin)
    # Put zero Doppler in the middle so it lines up with the velocity axis.
    rd = np.fft.fftshift(rd, axes=1)
    return 20 * np.log10(np.sum(np.abs(rd), axis=0) + 1e-12)


def axes(n_pulses, n_samples, waveform=None):
    """Range (m) and radial velocity (m/s, positive = receding) axes of the range-Doppler map"""
    w = waveform or WAVEFORM
    c = 3e8
    range_axis = (
        np.arange(n_samples) * c * w["fs"] * w["chirp_time"] / (2 * w["bandwidth"] * n_samples)
    )
    wavelength = c / w["fc"]
    velocity_axis = np.linspace(
        -wavelength / (4 * w["prp"]), wavelength / (4 * w["prp"]), n_pulses, endpoint=False
    )
    return range_axis, velocity_axis


def peak(rd_db, waveform=None):
    """Range (m) and radial velocity (m/s) of the strongest cell"""
    n_pulses, n_samples = rd_db.shape
    range_axis, velocity_axis = axes(n_pulses, n_samples, waveform)
    d_idx, r_idx = np.unravel_index(np.argmax(rd_db), rd_db.shape)
    return float(range_axis[r_idx]), float(velocity_axis[d_idx])


def save_plot(rd_db, title, path, waveform=None, max_range=40.0, markers=None):
    """
    Save the range-Doppler map as a PNG

    :param markers: Optional ``[(label, range_m, velocity_m_s), ...]`` drawn
        as ground-truth markers
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n_pulses, n_samples = rd_db.shape
    range_axis, velocity_axis = axes(n_pulses, n_samples, waveform)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    mesh = ax.pcolormesh(
        range_axis, velocity_axis, rd_db, vmin=rd_db.max() - 60, vmax=rd_db.max(), shading="auto"
    )
    for label, rng, vel in markers or ():
        ax.plot(rng, vel, marker="o", markersize=12, markerfacecolor="none",
                markeredgecolor="white", markeredgewidth=1.2)
        ax.annotate(label, (rng, vel), xytext=(8, 8), textcoords="offset points",
                    color="white", fontsize=8)
    ax.set_xlim(0, max_range)
    ax.set_xlabel("Range (m)")
    ax.set_ylabel("Radial velocity (m/s, + receding)")
    ax.set_title(title)
    fig.colorbar(mesh, label="dB")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
