#!/usr/bin/env python3
"""Re-run build123d-mcp printability evidence against the CURRENT STEPs.

Separates pure-Python staleness policy and evidence formatting from the
Docker/MCP JSON-RPC stdio adapter so policy and formatting are unit-testable
in-process via a fake runner adapter.

Usage (on oracle, where docker lives; run from anywhere):
  python3 cad/tests/rerun_printability.py --round r31 [--no-sandbox] [--force]
"""
from __future__ import annotations

import argparse
import json
import select
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Protocol

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))

import amr_sync  # noqa: E402

STEP_DIR = REPO / "cad" / "step"
EVIDENCE_DIR = REPO / "docs" / "evidence"
DEFAULT_SC_ROOT = Path("/home/ubuntu/ws/3dprint/amr_v31")

BUILD_VOLUME = "180 180 180"
SUPPORT_ANGLE = 45
NOZZLE_MM = 0.4


class PrintabilityRunner(Protocol):
    """Port for executing validate + analyze_printability on STEP files."""

    def run(self, parts: list[str], step_dir: Path) -> dict[str, Any]:
        ...


def build_cmd(no_sandbox: bool, repo_root: Path = REPO) -> list[str]:
    cmd = [
        "docker",
        "run",
        "--rm",
        "-i",
        "-u",
        "1001:1001",
        "-e",
        "HOME=/tmp",
        "-v",
        f"{repo_root}:{repo_root}",
        "-w",
        str(repo_root),
        "amr-build123d-mcp:latest",
        "--exec-timeout",
        "600",
    ]
    if no_sandbox:
        cmd.append("--no-sandbox")
    return cmd


class MCP:
    """Minimal JSON-RPC 2.0 stdio client for build123d-mcp."""

    def __init__(self, cmd: list[str]):
        self.p = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._next_id = 0

    def send(self, obj: dict[str, Any]) -> None:
        assert self.p.stdin is not None
        self.p.stdin.write(json.dumps(obj) + "\n")
        self.p.stdin.flush()

    def read_msg(self, timeout: int = 600) -> dict[str, Any] | None:
        deadline = time.time() + timeout
        while time.time() < deadline:
            r, _, _ = select.select([self.p.stdout], [], [], 30)
            if not r:
                if self.p.poll() is not None:
                    return None
                continue
            assert self.p.stdout is not None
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

    def call(self, method: str, params: dict[str, Any] | None = None, timeout: int = 600) -> dict[str, Any]:
        self._next_id += 1
        mid = self._next_id
        self.send({"jsonrpc": "2.0", "id": mid, "method": method, "params": params or {}})
        while True:
            msg = self.read_msg(timeout)
            if msg is None:
                raise RuntimeError(f"no response to {method}")
            if msg.get("id") == mid:
                return msg

    def tool(self, name: str, args: dict[str, Any], timeout: int = 600) -> str:
        resp = self.call("tools/call", {"name": name, "arguments": args}, timeout)
        if "error" in resp:
            raise RuntimeError(f"tool {name} error: {resp['error']}")
        content = resp.get("result", {}).get("content", [])
        texts = [c.get("text", "") for c in content if c.get("type") == "text"]
        return "\n".join(texts)


class DockerMCPAdapter:
    """Production PrintabilityRunner backed by amr-build123d-mcp:latest."""

    def __init__(self, no_sandbox: bool = False, repo_root: Path = REPO):
        self.no_sandbox = no_sandbox
        self.repo_root = repo_root

    def run(self, parts: list[str], step_dir: Path) -> dict[str, Any]:
        mcp = MCP(build_cmd(self.no_sandbox, repo_root=self.repo_root))
        results: dict[str, Any] = {}
        try:
            init = mcp.call(
                "initialize",
                {
                    "protocolVersion": "2024-11-05",
                    "capabilities": {},
                    "clientInfo": {"name": "rerun_printability", "version": "0.2"},
                },
                timeout=120,
            )
            print("INIT ok:", "result" in init)
            mcp.send({"jsonrpc": "2.0", "method": "notifications/initialized"})
            code = "from build123d import *\n"
            for name in parts:
                code += f'{name} = import_step("{step_dir / (name + ".step")}")\nshow({name}, "{name}")\n'
            print("EXECUTE import_step ...", flush=True)
            out = mcp.tool("execute", {"code": code}, timeout=600)
            print(out[:3000])
            results["_import"] = out
            for name in parts:
                print(f"VALIDATE {name} ...", flush=True)
                v = mcp.tool("validate", {"object_name": name}, timeout=600)
                print(v[:1500])
                print(f"PRINTABILITY {name} ...", flush=True)
                a = mcp.tool(
                    "analyze_printability",
                    {
                        "object_name": name,
                        "build_volume": BUILD_VOLUME,
                        "support_angle": SUPPORT_ANGLE,
                        "nozzle": NOZZLE_MM,
                    },
                    timeout=600,
                )
                print(a[:3000])
                results[name] = {"validate": v, "analyze_printability": a}
        finally:
            try:
                if mcp.p.stdin is not None:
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
        return results


def fmt_ts(epoch: float) -> str:
    return datetime.fromtimestamp(epoch, tz=timezone.utc).astimezone(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")


def check_stale(
    parts: list[str] | None = None,
    step_dir: Path = STEP_DIR,
    sc_root: Path | None = DEFAULT_SC_ROOT,
) -> tuple[bool, str]:
    """Return (stale: bool, report: str) using ADR 0003 SolidCraft-aware rules."""
    part_list = parts if parts is not None else amr_sync.printable_parts(include_legacy=False)
    spec_by_name = {p.name: p for p in amr_sync.PART_MANIFEST}
    sc_available = sc_root is not None and sc_root.is_dir()

    lines: list[str] = []
    stale = False
    for name in part_list:
        step = step_dir / f"{name}.step"
        if not step.exists():
            lines.append(f"  {name}.step: MISSING")
            stale = True
            continue
        mt = step.stat().st_mtime
        spec = spec_by_name.get(name)
        reasons: list[str] = []
        if sc_available and spec is not None and spec.solidcraft_native:
            assert sc_root is not None
            sc_file = sc_root / f"{name}.sc"
            sc_step = sc_root / "step" / f"{name}.step"
            if sc_file.is_file() and mt < sc_file.stat().st_mtime:
                reasons.append(f"older than {sc_file.name}")
            if sc_step.is_file() and amr_sync.md5_file(step) != amr_sync.md5_file(sc_step):
                reasons.append(f"differs from SolidCraft export {sc_step.name}")
        flag = "OK" if not reasons else "STALE (" + "; ".join(reasons) + ")"
        if reasons:
            stale = True
        lines.append(f"  {name}.step: {fmt_ts(mt)} {flag}")
    return stale, "\n".join(lines)


def run_printability(
    tag: str,
    runner: PrintabilityRunner,
    *,
    parts: list[str] | None = None,
    step_dir: Path = STEP_DIR,
    evidence_dir: Path = EVIDENCE_DIR,
    sc_root: Path | None = DEFAULT_SC_ROOT,
    force: bool = False,
) -> int:
    """Validate staleness, run printability checks via runner, and write evidence."""
    part_list = parts if parts is not None else amr_sync.printable_parts(include_legacy=False)
    txt_path = evidence_dir / f"mcp_printability_{tag}.txt"
    json_path = evidence_dir / f"mcp_printability_{tag}.json"

    stale, report = check_stale(parts=part_list, step_dir=step_dir, sc_root=sc_root)
    print("STEP staleness check:\n" + report)
    if stale and not force:
        print(
            f"REFUSED: STEPs are stale vs SolidCraft sources — re-export STEPs first, "
            f"then re-run this script. No output written ({txt_path.name} not created)."
        )
        return 2
    if stale:
        print("WARNING: --force given; stamping evidence for stale STEPs.")

    run_at = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M %Z")
    header = (
        f"Run: {run_at} — AMR round {tag} "
        f"(validate + analyze_printability on {len(part_list)} printable STEPs; "
        f"build123d-mcp validate/analyze_printability, "
        f'build_volume="{BUILD_VOLUME}", support_angle={SUPPORT_ANGLE}, {NOZZLE_MM} mm nozzle)\n'
        f"Guard: {'FORCED (STEPs stale — see staleness check above)' if stale else 'STEPs synced'}\n"
        f"STEPs:\n{report}\n"
    )
    print(header, flush=True)

    results = runner.run(part_list, step_dir)
    results["run"] = {
        "round": f"blind round {tag}",
        "run_at": run_at,
        "guard": "forced-stale" if stale else "steps-synced",
        "note": (
            f"build123d-mcp validate + analyze_printability on {len(part_list)} "
            f"printable STEPs; see cad/tests/rerun_printability.py"
        ),
    }

    evidence_dir.mkdir(parents=True, exist_ok=True)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(results, f, indent=1)
    with open(txt_path, "w", encoding="utf-8") as f:
        f.write(header + "\n")
        for name in part_list:
            r = results.get(name, {})
            f.write(
                f"===== {name} =====\n-- validate --\n{r.get('validate', '')}\n"
                f"-- analyze_printability --\n{r.get('analyze_printability', '')}\n\n"
            )
    print(f"SAVED {txt_path} + {json_path}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--round", required=True, help="round tag for the output files, e.g. r31")
    ap.add_argument("--no-sandbox", action="store_true")
    ap.add_argument("--force", action="store_true", help="override the staleness guard")
    ap.add_argument("--include-legacy", action="store_true", help="include obsolete_legacy parts")
    args = ap.parse_args()

    parts = amr_sync.printable_parts(include_legacy=args.include_legacy)
    runner = DockerMCPAdapter(no_sandbox=args.no_sandbox)
    return run_printability(args.round, runner, parts=parts, force=args.force)


if __name__ == "__main__":
    raise SystemExit(main())
