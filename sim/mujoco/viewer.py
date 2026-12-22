#!/usr/bin/env python3
"""Interactive MuJoCo viewer for the AMR v3.1 Exo-Cage scenes."""

from __future__ import annotations

import argparse
import pathlib
import time

import mujoco
import mujoco.viewer

HERE = pathlib.Path(__file__).resolve().parent
SCENES = {
    "empty": HERE / "scene_empty.xml",
    "indoor_room": HERE / "scene_indoor_room.xml",
}


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch interactive MuJoCo viewer for AMR.")
    parser.add_argument(
        "--scene",
        choices=sorted(SCENES.keys()),
        default="indoor_room",
        help="Scene XML to load (default: indoor_room).",
    )
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(SCENES[args.scene]))
    data = mujoco.MjData(model)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()
            elapsed = time.time() - step_start
            remaining = model.opt.timestep - elapsed
            if remaining > 0.0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
