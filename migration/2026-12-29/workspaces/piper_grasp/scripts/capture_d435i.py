#!/usr/bin/env python3

import argparse
import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs


def capture(output_dir, width=640, height=480, fps=30):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    ctx = rs.context()
    devices = ctx.query_devices()

    if len(devices) == 0:
        raise RuntimeError("RealSense 카메라를 찾지 못했습니다.")

    print("Detected cameras:")
    for dev in devices:
        print(
            " -",
            dev.get_info(rs.camera_info.name),
            dev.get_info(rs.camera_info.serial_number),
        )

    pipeline = rs.pipeline()
    config = rs.config()

    config.enable_stream(
        rs.stream.color,
        width, height,
        rs.format.bgr8,
        fps,
    )

    config.enable_stream(
        rs.stream.depth,
        width, height,
        rs.format.z16,
        fps,
    )

    profile = pipeline.start(config)

    try:
        depth_sensor = profile.get_device().first_depth_sensor()
        depth_scale = depth_sensor.get_depth_scale()

        # Depth를 RGB 카메라 좌표계로 정렬
        align = rs.align(rs.stream.color)

        # 자동 노출 안정화
        for _ in range(60):
            pipeline.wait_for_frames()

        frames = None
        color_frame = None
        depth_frame = None

        for _ in range(30):
            candidate = align.process(
                pipeline.wait_for_frames()
            )

            c = candidate.get_color_frame()
            d = candidate.get_depth_frame()

            if c and d:
                frames = candidate
                color_frame = c
                depth_frame = d
                break

        if frames is None:
            raise RuntimeError("동기화된 RGB-D 프레임 확보 실패")

        color = np.asanyarray(color_frame.get_data()).copy()
        depth = np.asanyarray(depth_frame.get_data()).copy()

        if depth.dtype != np.uint16:
            raise RuntimeError("Depth가 uint16이 아닙니다.")

        intr = color_frame.profile.as_video_stream_profile().intrinsics

        if color.shape[:2] != depth.shape[:2]:
            raise RuntimeError("RGB와 Depth 해상도 불일치")

        cv2.imwrite(str(output_dir / "color.png"), color)
        cv2.imwrite(str(output_dir / "depth.png"), depth)

        meta = {
            "camera": "Intel RealSense D435i",
            "serial_number": profile.get_device().get_info(
                rs.camera_info.serial_number
            ),
            "timestamp": datetime.now().astimezone().isoformat(),
            "frame_id": "wrist_d435i_color_optical_frame",
            "depth_aligned_to": "color",
            "width": intr.width,
            "height": intr.height,
            "fx": intr.fx,
            "fy": intr.fy,
            "cx": intr.ppx,
            "cy": intr.ppy,
            "camera_matrix": [
                [intr.fx, 0.0, intr.ppx],
                [0.0, intr.fy, intr.ppy],
                [0.0, 0.0, 1.0],
            ],
            "distortion_model": str(intr.model),
            "distortion_coefficients": list(intr.coeffs),
            "depth_scale_m_per_unit": depth_scale,
            "depth_format": "uint16",
            "color_format": "BGR8 in PNG",
            "color_timestamp_ms": color_frame.get_timestamp(),
            "depth_timestamp_ms": depth_frame.get_timestamp(),
        }

        (output_dir / "camera_info.json").write_text(
            json.dumps(meta, indent=2),
            encoding="utf-8",
        )

        valid = depth > 0

        print("\n=== CAPTURE SUCCESS ===")
        print("Resolution:", intr.width, "x", intr.height)
        print("Depth scale:", depth_scale, "m/unit")
        print("Valid depth:", f"{valid.mean() * 100:.1f}%")

        if np.any(valid):
            distances = depth[valid].astype(np.float64) * depth_scale
            print(
                "Depth range:",
                f"{distances.min():.3f} ~ {distances.max():.3f} m",
            )

        print("Output:", output_dir)

    finally:
        pipeline.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        default=str(Path.home() / "piper_grasp/captures/latest"),
    )
    args = parser.parse_args()

    capture(args.output)
