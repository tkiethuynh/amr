#!/usr/bin/env python3
"""Re-run build123d-mcp printability evidence against the CURRENT STEPs.

Blind-review round 15, minor n2: docs/evidence/ held only r8/r10/r12 files
and no re-run script existed in the repo, so every round re-stamped the r12
evidence stale. This script is the re-run: it drives build123d-mcp headlessly
over the MCP stdio protocol inside amr-build123d-mcp:latest (same mechanism
as the round-8/10/12 runs, whose driver lived only on the build VM as
/home/ubuntu/mcp_run_r12.py), runs validate + analyze_printability on the
8 printable STEPs, and saves docs/evidence/mcp_printability_<round>.txt
(+ .json).

Usage (on oracle, where docker lives; run from anywhere):
  python3 cad/tests/rerun_printability.py --round r15 [--no-sandbox] [--force]

STALENESS GUARD: the script REFUSES to write output when any STEP is older
than the newest cad/src/*.py source file — that means the STEPs predate the
current source and the evidence would be stale the moment it is written.
Run it only after a passing main build has regenerated the STEPs. --force
overrides the guard; use it only if the source change is known not to
change geometry, and say so in the output header.

It writes NO output until the MCP run completes; a failed run leaves the
previous evidence files untouched. Do NOT hand-write or copy an old
round's files to a new round name.
"""
import argparse
import json
import select
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]  # cad/tests/ -> repo root
STEP_DIR = REPO / "cad" / "step"
EVIDENCE_DIR = REPO / "docs" / "evidence"

PARTS = [
    "exo_lower_tub",
    "exo_upper_deck",
    "exo_lidar_crown",
    "camera_v2_mount",
    "realsense_d435i_mount",
    "exo_rear_spacer_35mm",
    "exo_no23_shim_8mm",
]


def build_cmd(no_sandbox):
    cmd = ["docker", "run", "--rm", "-i",
           "-u", "1001:1001", "-e", "HOME=/tmp",
           "-v", "/home/ubuntu/ws:/home/ubuntu/ws",
           "-w", "/home/ubuntu/ws/amr",
           "amr-build123d-mcp:latest",
           "--exec-timeout", "600"]
    if no_sandbox:
        cmd.append("--no-sandbox")
    return cmd


class MCP:
    def __init__(self, cmd):
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True, bufsize=1)
        self._next_id = 0

    def send(self, obj):
        self.p.stdin.write(json.dumps(obj) + "\n")
        self.p.stdin.flush()

    def read_msg(self, timeout=600):
        deadline = time.time() + timeout
        while time.time() < deadline:
            r, _, _ = select.select([self.p.stdout], [], [], 30)
            if not r:
                if self.p.poll() is not None:
                    return None
                continue
            chunk = self.p.stdout.readline()
            if not chunk:
                return None
            chunk = chunk.strip()
            if not chunk:
                continue
            try:
                return json.loads(chunk)
            except json.JSONDecodeError:
                print("NON-JSON LINE:", chunk[:300], file=sys.stderr)
        return None

    def call(self, method, params=None, timeout=600):
        self._next_id += 1
        mid = self._next_id
        self.send({"jsonrpc": "2.0", "id": mid, "method": method,
                   "params": params or {}})
        while True:
            msg = self.read_msg(timeout)
            if msg is None:
                raise RuntimeError(f"no response to {method}")
            if msg.get("id") == mid:
                return msg
            # notification / other: ignore, keep waiting

    def tool(self, name, args, timeout=600):
        resp = self.call("tools/call",
                         {"name": name, "arguments": args}, timeout)
        if "error" in resp:
            raise RuntimeError(f"tool {name} error: {resp['error']}")
        content = resp.get("result", {}).get("content", [])
        texts = [c.get("text", "") for c in content if c.get("type") == "text"]
        return "\n".join(texts)


def fmt_ts(epoch):
    return datetime.fromtimestamp(epoch, tz=timezone.utc).astimezone(
        timezone.utc).strftime("%Y-%m-%d %H:%M UTC")


def check_stale():
    """Return (stale: bool, report: str). STEPs older than newest source = stale."""
    src_files = sorted((REPO / "cad" / "src").glob("*.py"))
    newest_src = max(f.stat().st_mtime for f in src_files)
    newest_src_name = max(src_files, key=lambda f: f.stat().st_mtime).name
    lines = []
    stale = False
    for name in PARTS:
        step = STEP_DIR / f"{name}.step"
        if not step.exists():
            lines.append(f"  {name}.step: MISSING")
            stale = True
            continue
        mt = step.stat().st_mtime
        flag = "OK" if mt >= newest_src else "STALE (older than source)"
        if mt < newest_src:
            stale = True
        lines.append(f"  {name}.step: {fmt_ts(mt)} {flag}")
    lines.append(f"  newest source: {newest_src_name} {fmt_ts(newest_src)}")
    return stale, "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--round", required=True,
                    help="round tag for the output files, e.g. r15")
    ap.add_argument("--no-sandbox", action="store_true")
    ap.add_argument("--force", action="store_true",
                    help="override the staleness guard (see header)")
    args = ap.parse_args()
    tag = args.round
    txt_path = EVIDENCE_DIR / f"mcp_printability_{tag}.txt"
    json_path = EVIDENCE_DIR / f"mcp_printability_{tag}.json"

    stale, report = check_stale()
    print("STEP staleness check:\n" + report)
    if stale and not args.force:
        print(f"REFUSED: STEPs are stale vs cad/src/*.py — re-run the main "
              f"build to regenerate them first, then re-run this script. "
              f"No output written ({txt_path.name} not created).")
        return 2
    if stale:
        print("WARNING: --force given; stamping evidence for STEPs that "
              "predate the current source. Record why in the run header.")

    run_at = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M %Z")
    header = (f"Run: {run_at} — AMR round {tag} "
              f"(validate + analyze_printability on the 7 printable STEPs; "
              f"build123d-mcp validate/analyze_printability, "
              f"build_volume=\"180 180 180\", support_angle=45, 0.4 mm nozzle)\n"
              f"Guard: {'FORCED (STEPs stale vs source — see staleness check above)' if stale else 'STEPs newer than cad/src/*.py'}\n"
              f"STEPs:\n{report}\n")
    print(header, flush=True)

    mcp = MCP(build_cmd(args.no_sandbox))
    results = {}
    try:
        init = mcp.call("initialize", {"protocolVersion": "2024-11-05",
                                       "capabilities": {},
                                       "clientInfo": {"name": "rerun_printability", "version": "0.1"}},
                        timeout=120)
        print("INIT ok:", "result" in init)
        mcp.send({"jsonrpc": "2.0", "method": "notifications/initialized"})
        code = "from build123d import *\n"
        for name in PARTS:
            code += f'{name} = import_step("{STEP_DIR / (name + ".step")}")\nshow({name}, "{name}")\n'
        print("EXECUTE import_step ...", flush=True)
        out = mcp.tool("execute", {"code": code}, timeout=600)
        print(out[:3000])
        results["_import"] = out
        for name in PARTS:
            print(f"VALIDATE {name} ...", flush=True)
            v = mcp.tool("validate", {"object_name": name}, timeout=600)
            print(v[:1500])
            print(f"PRINTABILITY {name} ...", flush=True)
            a = mcp.tool("analyze_printability",
                         {"object_name": name, "build_volume": "180 180 180",
                          "support_angle": 45, "nozzle": 0.4}, timeout=600)
            print(a[:3000])
            results[name] = {"validate": v, "analyze_printability": a}
    finally:
        try:
            mcp.p.stdin.close()
        except Exception:
            pass
        try:
            mcp.p.terminate()
        except Exception:
            pass
        try:
            mcp.p.wait(timeout=10)
        except Exception:
            mcp.p.kill()

    results["run"] = {
        "round": f"blind round {tag}",
        "run_at": run_at,
        "guard": "forced-stale" if stale else "steps-newer-than-source",
        "note": ("build123d-mcp validate + analyze_printability on the "
                 "8 printable STEPs; see cad/tests/rerun_printability.py"),
    }
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    with open(json_path, "w") as f:
        json.dump(results, f, indent=1)
    with open(txt_path, "w") as f:
        f.write(header + "\n")
        for name in PARTS:
            r = results.get(name, {})
            f.write(f"===== {name} =====\n-- validate --\n{r.get('validate', '')}\n"
                    f"-- analyze_printability --\n{r.get('analyze_printability', '')}\n\n")
    print(f"SAVED {txt_path} + {json_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
