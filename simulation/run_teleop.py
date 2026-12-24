"""Start the integrated DHandControl runner with a simulation-only output."""
from pathlib import Path
import sys


def main(argv=None):
    scripts = Path(__file__).resolve().parents[1] / "DHandControl/scripts"
    sys.path.insert(0, str(scripts))
    from mh6_teleop_run import main as teleop
    return teleop(["--mujoco", *(sys.argv[1:] if argv is None else argv)])


if __name__ == "__main__":
    raise SystemExit(main())
