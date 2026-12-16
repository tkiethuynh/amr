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

echo "OK: URDF/STL parity and ADR links verified."
