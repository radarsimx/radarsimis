"""
Make a locally built RadarSimPy importable in this Isaac Sim environment.

RadarSimPy is not on PyPI; ``build.sh`` in the radarsimpy repository builds it
into ``<radarsimpy repo>/radarsimpy``. This links that folder into the
environment's site-packages, so a rebuild is picked up without re-running
this script.

    uv run python scripts/link_radarsimpy.py [path/to/radarsimpy/repo]
"""

import site
import sys
from pathlib import Path

DEFAULT_REPO = Path.home() / "Workspace" / "radarsimpy"


def main() -> int:
    repo = Path(sys.argv[1]).expanduser() if len(sys.argv) > 1 else DEFAULT_REPO
    package = (repo / "radarsimpy").resolve()
    if not (package / "__init__.py").is_file():
        print(f"No built package at {package}. Run build.sh in {repo} first.")
        return 1

    site_packages = Path(site.getsitepackages()[0])
    link = site_packages / "radarsimpy"
    if link.is_symlink() or link.exists():
        if link.is_symlink() and link.resolve() == package:
            print(f"Already linked: {link} -> {package}")
            return 0
        if not link.is_symlink():
            print(f"{link} exists and is not a link; remove it first.")
            return 1
        link.unlink()
    link.symlink_to(package, target_is_directory=True)
    print(f"Linked {link} -> {package}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
