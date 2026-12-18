"""Convenience launcher that also works without installing the package:

    python simulation/run_sim.py                # 2D GUI
    python simulation/run_sim.py --live3d       # live 3D view in the browser
    (same options as python -m autopark.sim)

Only the third-party requirements must be installed (pip install -r requirements.txt,
with or without a virtual environment); src/ is added to the import path here.
"""
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from autopark.sim.__main__ import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
