#!/usr/bin/env python3
"""Send captured RGB-D to astrago, run GraspGen-X, receive fresh result."""

import json
import shlex
import subprocess
from pathlib import Path

LOCAL = Path.home() / "piper_grasp/captures/latest"
HOST = "GRASPGEN_HOST"

PROJECT = (
    "/data/team/users/suhwan/grasp-pose/"
    "graspgenx-realsense"
)

INPUTS = [
    "color.png",
    "depth.png",
    "camera_info.json",
    "roi.json",
]


def run(args):
    print("+", " ".join(map(str, args)), flush=True)
    subprocess.run(args, check=True, timeout=240)


def main():
    for name in INPUTS:
        if not (LOCAL / name).is_file():
            raise RuntimeError(f"Missing input: {name}")

    # Remove the old result before inference.
    result_path = LOCAL / "grasp_result.json"
    result_path.unlink(missing_ok=True)

    # A unique remote directory prevents stale-result reuse.
    remote = subprocess.check_output(
        [
            "ssh",
            "-o", "BatchMode=yes",
            HOST,
            "mktemp -d /tmp/piper-graspgenx-XXXXXXXX"
        ],
        text=True,
        timeout=15,
    ).strip()

    if not remote.startswith("/tmp/piper-graspgenx-"):
        raise RuntimeError("Unexpected remote directory")

    print("Remote job directory:", remote)

    try:
        run([
            "scp",
            "-q",
            *[str(LOCAL / name) for name in INPUTS],
            f"{HOST}:{remote}/",
        ])

        command = (
            f"cd {shlex.quote(PROJECT)} && "
            f".venv/bin/python "
            f"scripts/infer_captured_rgbd.py "
            f"{shlex.quote(remote)}"
        )

        print("\n=== A100 GRASPGEN-X ===", flush=True)

        run([
            "ssh",
            "-o", "BatchMode=yes",
            HOST,
            command,
        ])

        run([
            "scp",
            "-q",
            f"{HOST}:{remote}/grasp_result.json",
            str(result_path),
        ])

        data = json.loads(result_path.read_text())

        if data.get("pose_convention") != "T_camera_grasp_base":
            raise RuntimeError("Unexpected grasp pose convention")

        candidates = data.get("candidates", [])

        if not candidates:
            raise RuntimeError("No GraspGen-X candidates")

        print("\n=== INFERENCE COMPLETE ===")
        print("Candidates:", len(candidates))
        print("Top confidence:", candidates[0]["confidence"])
        print("Saved:", result_path)

    finally:
        # Clean only the unique directory created by this invocation.
        subprocess.run(
            [
                "ssh",
                "-o", "BatchMode=yes",
                HOST,
                f"rm -rf -- {shlex.quote(remote)}",
            ],
            timeout=15,
            check=False,
        )


if __name__ == "__main__":
    main()
