# CLAUDE.md — Autonomous Parking with Nonholonomic Motion Planning

## Purpose
Course project (Autonomous Driving & Optimal Control): plan and execute collision-free parking
maneuvers for a car-like (nonholonomic) vehicle in tight spaces, and show that a geometrically
feasible path is not necessarily trackable by the vehicle's controller and physical model.
The full plan, requirement traceability and phase acceptance criteria live in `docs/PLAN.md`.

## Folder layout (FIXED — do not rename/move/delete top-level folders)
- `src/autopark/` — Python package (geometry, vehicle, collision, planners, controllers, sim, experiments, viz, report)
- `simulation/` — run scripts, `scenarios/*.yaml`, `viewer3d/` (Three.js), `results/` (experiment CSV/JSON)
- `docs/` — `PLAN.md`, traceability, generated report (`docs/report/`)
- `references/` — `references.md`, `references.bib`, `source_map.md`, `pdf/` (git-ignored)
- `assets/` — generated figures and media
- `tests/` — pytest suite (pending approval, see PLAN.md Question 1)
- `CV/` — team CVs, never touch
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
python -m autopark.sim --scenario S01                    # live 2D simulation
python -m autopark.experiments run --all                 # experiments -> simulation/results/
python -m autopark.report build                          # docs/report/*.md -> .docx (+ .pdf)
```
(Commands become valid as phases are implemented; keep this list in sync.)

## Coding standards
- Python 3.11, type hints, dataclasses for configs, numpy vectorization in hot loops.
- Planners only use `vehicle.kinematic`; execution only uses `vehicle.plant` (enforced by a test).
- Every planner/controller returns structured results with a failure reason from the taxonomy in PLAN.md §6.3.
- All randomness through `numpy.random.default_rng(seed)`; seeds come from scenario/experiment config.
- Report numbers, tables and figures are generated from `simulation/results/` only — never typed by hand.
- Each phase ends with tests run and acceptance criteria checked.

## Do NOT
- Use ROS/ROS2, Gazebo, or any Linux-only / compile-from-source dependency.
- Change the folder structure without approval.
- Invent references, DOIs, numbers or results. Unverified items are marked `doğrulanmadı`.
- Copy code from PythonRobotics (use it only for comparison/verification, with attribution).
- Hide failures: log them with reasons and report them.
- Mention Claude in commits (no `Co-Authored-By`, no "Generated with" lines). Commit under the configured git user.
- Push to the remote without the user's explicit approval.
