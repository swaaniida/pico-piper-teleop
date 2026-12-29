#!/usr/bin/env python3
"""PICO layout: right stick=linear/yaw, left stick=base pitch/roll."""

from __future__ import annotations

import sys

from pico_mujoco_teleop import main


if __name__ == "__main__":
    main(["--body-joystick-layout", *sys.argv[1:]])
