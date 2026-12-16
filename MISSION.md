# Mission: Migrate Fully to SolidCraft & Master CAD Tool Selection

## Why
You want to stop straddling two CAD workflows (`build123d` Python + SolidCraft) and migrate your AMR hardware workflow cleanly to SolidCraft, while knowing exactly when `build123d` (or another tool) still earns its keep.

## Success looks like
- You can decide in under 30 seconds whether a part or task belongs in SolidCraft, `build123d`, or `urdf`.
- You can import, remodel parametrically, inspect (`inspect.thickness`, `measure`, `inspect.interference`), and export/render parts in SolidCraft without breaking `sim2real` datums.
- You can migrate an existing `build123d` part into a clean, parameter-driven `.sc` design under `/home/ubuntu/ws/3dprint/`.

## Constraints
- `r31` PETG parts are already printed; avoid unnecessary reprints unless a small part or `sim2real`/fit issue requires it.
- Preserve `sim2real` datums between physical CAD and `urdf/amr_base.urdf.xacro`.

## Out of scope
- Rewriting all `4,371` `build_all.py` Python B-Rep checks from scratch in SolidCraft right away.
- Gazebo/Nav2 tuning (separate from CAD modeling).
