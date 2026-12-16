# SolidCraft as Primary CAD Workspace

We migrated all active AMR v3.1 CAD parts and the full assembly into `/home/ubuntu/ws/3dprint/amr_v31/*.sc` so SolidCraft is now the primary CAD workspace for modeling, thickness/interference inspection, RTX 3070 rendering, and `solidcraft.001060.xyz` sharing. `camera_v2_mount.sc`, `exo_lower_tub.sc`, `exo_upper_deck.sc`, and `exo_lidar_crown.sc` are rebuilt natively with live SolidCraft parameters and linked into `full_amr_assembly.sc`, while `realsense_d435i_mount.sc` and `stock_metal_base_no1.sc` remain STEP-imported `.sc` designs until they need parametric edits.

## Considered Options

- **SolidCraft workbench with `build123d` backport (superseded ADR 0001)**: We did this during the `r31` review, and dropped it as the primary workflow because maintaining two CAD sources adds double-entry overhead when `SolidCraft` already provides B-Rep modeling, thickness/interference checks, GPU renders, and web sharing.
- **Keep `cad/src/` (`build123d`) as legacy verification**: After syncing the `camera_v2_mount` gusset relief (`PICAM_GUSSET_Z_TOP = 9.5`) into `cad/src/params.py`, `cad/src/` geometry is frozen for `build_all.py --check-only`'s legacy assembly checks and `3mf` plate packing until all large parts are rebuilt natively in SolidCraft; structural refactors inside `cad/src/` that preserve geometry and `--check-only` outputs are permitted.
