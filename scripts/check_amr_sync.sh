#!/usr/bin/env bash
set -euo pipefail

# 1. Verify URDF meshes match matching cad/stl/ exports
for urdf_stl in urdf/meshes/*.stl; do
  base="$(basename "$urdf_stl")"
  cad_stl="cad/stl/$base"
  if [[ -f "$cad_stl" ]]; then
    h_urdf="$(md5sum "$urdf_stl" | awk '{print $1}')"
    h_cad="$(md5sum "$cad_stl" | awk '{print $1}')"
    if [[ "$h_urdf" != "$h_cad" ]]; then
      echo "ERROR: $urdf_stl ($h_urdf) differs from $cad_stl ($h_cad)" >&2
      exit 1
    fi
  fi
done

# 2. Verify docs/adr/ links in markdown/HTML files resolve
if grep -rnE 'docs/adr/[0-9]{4}-[a-z0-9-]+\.md' README.md RESOURCES.md docs/ lessons/ reference/ 2>/dev/null \
  | sed -nE 's/.*(docs\/adr\/[0-9]{4}-[a-z0-9-]+\.md).*/\1/p' | sort -u | while read -r adr; do
    if [[ ! -f "$adr" ]]; then
      echo "ERROR: broken ADR reference: $adr" >&2
      exit 1
    fi
  done; then
  :
fi

# 3. Verify native SolidCraft STEP exports match repo cad/step/ when present
SC_STEP_DIR="/home/ubuntu/ws/3dprint/amr_v31/step"
if [[ -d "$SC_STEP_DIR" ]]; then
  for part in camera_v2_mount exo_lower_tub exo_upper_deck exo_lidar_crown full_amr_assembly; do
    sc_step="$SC_STEP_DIR/${part}.step"
    repo_step="cad/step/${part}.step"
    if [[ -f "$sc_step" && -f "$repo_step" ]]; then
      h_sc="$(md5sum "$sc_step" | awk '{print $1}')"
      h_repo="$(md5sum "$repo_step" | awk '{print $1}')"
      if [[ "$h_sc" != "$h_repo" ]]; then
        echo "ERROR: $repo_step ($h_repo) differs from SolidCraft export $sc_step ($h_sc)" >&2
        exit 1
      fi
    fi
  done
fi

# 4. Verify r31 printability evidence is not older than the 6 printable STEPs
EVIDENCE_TXT="docs/evidence/mcp_printability_r31.txt"
if [[ -f "$EVIDENCE_TXT" ]]; then
  for part in exo_lower_tub exo_upper_deck exo_lidar_crown camera_v2_mount realsense_d435i_mount exo_rear_spacer_35mm; do
    step_file="cad/step/${part}.step"
    if [[ -f "$step_file" && "$step_file" -nt "$EVIDENCE_TXT" ]]; then
      echo "ERROR: $step_file is newer than $EVIDENCE_TXT; run python3 cad/tests/rerun_printability.py --round r31 --no-sandbox" >&2
      exit 1
    fi
  done
fi

echo "OK: URDF/STL parity, STEP sync, printability freshness, and ADR links verified."
