"""Convenience launcher: python simulation/run_sim.py [same options as python -m autopark.sim]."""
from autopark.sim.__main__ import main

if __name__ == "__main__":
    raise SystemExit(main())
