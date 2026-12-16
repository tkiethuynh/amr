# `cad/tests/` — Host Verification Suite

Pure-Python `in-process` tests (zero Docker/OCCT dependencies) run on the host in `<0.2s`:

```
python3 -m unittest discover -s cad/tests -p "test_*.py" -v
```

- `test_amr_sync.py`: `sim2real datum` parity (`cad/src/params.py` ↔ `urdf/amr_base.urdf.xacro` ↔ `urdf/amr_base.urdf`), STL/STEP parity, ADR link integrity, and canonical manifest roles.
- `test_analytic_margins.py`: 110 analytic clearance checks and Finding 27 overhangs.

Historical `build123d` / Docker equivalence and `build123d-mcp` printability scripts were removed per [ADR 0003](../../docs/adr/0003-solidcraft-primary-cad-workspace.md) now that SolidCraft is the sole CAD system.
