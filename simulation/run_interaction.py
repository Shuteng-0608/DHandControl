"""Run the contact scene from VS Code or a source checkout."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/"src"))
from dhand_sim.interaction_cli import main

if __name__ == "__main__":
    raise SystemExit(main())
