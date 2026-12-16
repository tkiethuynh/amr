# `cad/tests/` — Host Verification Suite

Pure-Python `in-process` tests (zero Docker/OCCT dependencies) run on the host in `<0.2s`:

```
python3 -m unittest discover -s cad/tests -p "test_*.py" -v
```

- `test_amr_sync.py`: `sim2real datum` parity (`cad/src/params.py` ↔ `urdf/amr_base.urdf.xacro` ↔ `urdf/amr_base.urdf`), ROS 2 controller YAML parity, STL/STEP/`.3mf` parity, SolidCraft `.sc` param parity, and ADR/README link checks.
- `test_analytic_margins.py`: 110 analytic clearance checks and Finding 27 overhangs.
- `test_build_production_plates.py`: pure-Python binary-STL watertightness, A1 mini bed/XY-gap validation, and `.3mf` round-trip packing.

Historical `build123d` / Docker equivalence and `build123d-mcp` printability scripts were removed per [ADR 0003](../../docs/adr/0003-solidcraft-primary-cad-workspace.md) now that SolidCraft is the sole CAD system.
