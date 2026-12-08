"""
Put a compiled RadarSimPy module into this project as ``radarsimpy/``.

RadarSimPy is not installed with pip: it is a pre-built folder that you copy
into your project. Isaac Sim 6.x runs Python 3.12, so the module must be the
Linux x86_64 build for Python 3.12.

    # A downloaded and extracted pre-built module
    uv run python scripts/setup_radarsimpy.py ~/Downloads/radarsimpy

    # A RadarSimPy source checkout you built with build.sh; --link picks up
    # later rebuilds without running this script again
    uv run python scripts/setup_radarsimpy.py --link ~/src/radarsimpy

The path can be the ``radarsimpy/`` folder itself or a folder that contains it.
"""

import argparse
import importlib
import shutil
import site
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parent.parent
TARGET = PROJECT / "radarsimpy"
EXTENSION = "simulator.cpython-312-x86_64-linux-gnu.so"
DOWNLOAD_HINT = (
    "Download the Linux x86_64 module for Python 3.12 "
    "(https://radarsimx.com/product/radarsimpy/), or build RadarSimPy from "
    "source with Python 3.12."
)


def find_module(path: Path) -> Path:
    """The radarsimpy package folder at or inside ``path``"""
    for candidate in (path, path / "radarsimpy"):
        if (candidate / "__init__.py").is_file() and (candidate / "radar.py").is_file():
            return candidate.resolve()
    raise SystemExit(
        f"No RadarSimPy module at {path}. Pass the radarsimpy/ folder, or the "
        "folder that contains it. For a source checkout, run build.sh first."
    )


def check_abi(module: Path) -> None:
    """Stop unless the module was built for this environment"""
    if (module / EXTENSION).is_file() and (module / "libradarsimcpp.so").is_file():
        return
    found = sorted(p.name for p in module.glob("simulator.*"))
    raise SystemExit(
        f"{module} is not a Linux x86_64 Python 3.12 build "
        f"(expected {EXTENSION} and libradarsimcpp.so, found "
        f"{', '.join(found) or 'no simulator module'}).\n{DOWNLOAD_HINT}"
    )


def remove_stale_site_link() -> None:
    """Remove the site-packages link made by the old link_radarsimpy.py"""
    for directory in site.getsitepackages():
        link = Path(directory) / "radarsimpy"
        if link.is_symlink():
            link.unlink()
            print(f"Removed old link {link}")


def install(module: Path, link: bool, force: bool) -> None:
    """Copy or link ``module`` to ``TARGET``"""
    if TARGET.is_symlink():
        TARGET.unlink()
    elif TARGET.exists():
        if module == TARGET.resolve():
            return
        if not force:
            raise SystemExit(f"{TARGET} already exists. Pass --force to replace it.")
        shutil.rmtree(TARGET)

    if link:
        TARGET.symlink_to(module, target_is_directory=True)
        print(f"Linked {TARGET} -> {module}")
    else:
        shutil.copytree(module, TARGET, ignore=shutil.ignore_patterns("__pycache__"))
        print(f"Copied {module} -> {TARGET}")


def verify() -> None:
    """Import the module from this project and report what it is"""
    sys.path.insert(0, str(PROJECT))
    radarsimpy = importlib.import_module("radarsimpy")
    try:
        importlib.import_module("radarsimpy.isaac_kit")
    except ImportError as err:
        raise SystemExit(
            f"RadarSimPy {radarsimpy.__version__} has no isaac_kit ({err}). "
            "Use a newer release, or build RadarSimPy from source."
        ) from err
    from radarsimpy.simulator import gpu_available

    print(f"RadarSimPy {radarsimpy.__version__} with isaac_kit, GPU available: {gpu_available()}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("path", type=Path, help="radarsimpy/ folder, or the folder containing it")
    parser.add_argument("--link", action="store_true", help="symlink instead of copying")
    parser.add_argument("--force", action="store_true", help="replace an existing radarsimpy/")
    args = parser.parse_args()

    module = find_module(args.path.expanduser())
    check_abi(module)
    remove_stale_site_link()
    install(module, args.link, args.force)
    verify()


if __name__ == "__main__":
    main()
