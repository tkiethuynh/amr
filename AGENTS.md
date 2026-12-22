# AMR Agent Navigation

- **Primary CAD workspace**: SolidCraft `.sc` designs and RTX 3070 renders live in `/home/ubuntu/ws/3dprint/amr_v31/` (see [ADR 0003](docs/adr/0003-solidcraft-primary-cad-workspace.md)).
- **`sim2real` contract**: [urdf/amr_base.urdf.xacro](urdf/amr_base.urdf.xacro) owns sensor poses and kinematics (see [ADR 0002](docs/adr/0002-preserve-sim2real-datums-on-printed-r31.md)); keep `urdf/meshes/*.stl` byte-identical to matching `cad/stl/*.stl` files.
- **Simulation stack**: [sim/README.md](sim/README.md) covers MuJoCo (`sim/mujoco/`), Gazebo Harmonic / ROS 2 Jazzy (`sim/gazebo/`, `amr_gazebo`), and Docker (`sim/docker/`).
- **Host fast checks**: Run `python3 -m unittest discover -s cad/tests -p "test_*.py"`, `python3 cad/src/analytic_margins.py`, and `bash scripts/check_amr_sync.sh` on the host (<0.2s) before commits.
- **Pre-commit guardrail**: `.git/hooks/pre-commit` runs `check_amr_sync.sh` and the host `unittest` suite automatically.

## Agent skills

### Issue tracker

Issues live in GitHub (`tkiethuynh/amr`) via the `gh` CLI. See `docs/agents/issue-tracker.md`.

### Triage labels

Standard canonical labels (`needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`). See `docs/agents/triage-labels.md`.

### Domain docs

Single-context (`GLOSSARY.md` + `docs/adr/` at repo root). See `docs/agents/domain.md`.
