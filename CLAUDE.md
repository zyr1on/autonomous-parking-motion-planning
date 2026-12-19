# CLAUDE.md — Autonomous Parking with Nonholonomic Motion Planning

## Purpose
Course project (Autonomous Driving & Optimal Control): plan and execute collision-free parking
maneuvers for a car-like (nonholonomic) vehicle in tight spaces, and show that a geometrically
feasible path is not necessarily trackable by the vehicle's controller and physical model.
The full plan, requirement traceability and phase acceptance criteria live in `docs/PLAN.md`.

## Folder layout (FIXED — do not rename/move/delete top-level folders)
- `src/autopark/` — Python package (geometry, vehicle, collision, planners, controllers, sim, experiments, viz, report)
- `simulation/` — run scripts, `scenarios/*.yaml`, `viewer3d/` (Three.js)
- `results/` — experiment CSV/JSON, summary tables, test reports (required by the course template)
- `docs/` — `PLAN.md`, traceability, generated report (`docs/report/`; only the PDF is versioned)
- `references/` — `references.md`, `references.bib`, `source_map.md`, `pdf/` (git-ignored)
- `assets/` — generated figures and media
- `tests/` — pytest suite (approved by the user); `tests/dev/` holds optional cross-checks
- `cv/` — team CVs (renamed from `CV/` to match the course template), never edit the CVs
New top-level folders require justification and user approval first.

## Language rules
- Code, identifiers, comments, docstrings, commit messages: **English**.
- README.md, reports, all user-facing documents: **Turkish**.
- The four project blocks (AREA, CASE STUDY, EXPECTED WORKING SIMILATION, THEORECTIAL REPORT) must be
  quoted verbatim (including original spelling) wherever cited.

## Commands (Windows; Python is reached via the `py` launcher)
```powershell
py -m venv .venv; .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
pytest                                                   # all tests
python -m autopark.sim                                  # live 2D simulation (GUI)
python -m autopark.sim --scenario S02 --headless --gif x.gif --html3d x.html
python -m autopark.sim --live3d                         # live 3D (local server + browser, 127.0.0.1:8765)
python -m autopark.experiments run --all                 # experiments -> results/ (parallel, CPU count - 1 workers)
python -m autopark.experiments figures                   # assets/figures + results/summary
python -m autopark.experiments.tuning                    # controller tuning T0 (equal budget)
python -m autopark.report build                          # report md -> docx (OMML) + pdf (Typst), README results block
python -m autopark.report refs                           # re-verify references (Crossref) and rebuild bib/md
python simulation/make_media.py                          # demo GIFs and 3D viewers
python tests/gui_walkthrough.py                          # scripted GUI walkthrough -> results/tests/gui/
python tests/gui_benchmark.py                            # 2D GUI frame time (TkAgg) -> results/tests/gui_performans.json
python tests/test_links.py                               # check relative links in the Markdown docs
python -m autopark.report.diagrams                       # docs/diagrams/*.png
```
Running the experiment runner and a heavy job at the same time can exhaust memory (16 GB machine); run them one after another.

## Coding standards
- Python 3.11, type hints, dataclasses for configs, numpy vectorization in hot loops.
- Planners only use `vehicle.kinematic`; execution only uses `vehicle.plant` (enforced by a test).
- Every planner/controller returns structured results with a failure reason from the taxonomy in PLAN.md §6.3.
- All randomness through `numpy.random.default_rng(seed)`; seeds come from scenario/experiment config.
- Report numbers, tables and figures are generated from `results/` only — never typed by hand.
- Each phase ends with tests run and acceptance criteria checked.

## Do NOT
- Use ROS/ROS2, Gazebo, or any Linux-only / compile-from-source dependency.
- Change the folder structure without approval.
- Invent references, DOIs, numbers or results. Unverified items are marked `doğrulanmadı`.
- Copy code from PythonRobotics (use it only for comparison/verification, with attribution).
- Hide failures: log them with reasons and report them.
- Mention Claude in commits (no `Co-Authored-By`, no "Generated with" lines). Commit under the configured git user.
- Write report numbers by hand: results text lives in `src/autopark/report/results.py` and reads `results/summary/`.
- Push to the remote without the user's explicit approval.
