"""Source-checkout entry point; also runnable directly from VS Code."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from dhand_sim.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
