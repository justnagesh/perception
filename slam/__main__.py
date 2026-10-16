"""Run the SLAM workflow on an image folder or video.

Example:
    python -m slam --input data/frames --fx 718.9 --fy 718.9 --cx 607.2 --cy 185.2
"""

import argparse
from pathlib import Path

import cv2
import numpy as np

from slam import Camera, SlamPipeline

IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp"}


def read_frames(source: Path):
    if source.is_dir():
        for path in sorted(p for p in source.iterdir() if p.suffix.lower() in IMAGE_EXTS):
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is not None:
                yield image
        return

    cap = cv2.VideoCapture(str(source))
    if not cap.isOpened():
        raise SystemExit(f"Could not open input: {source}")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame
    finally:
        cap.release()


def main() -> None:
    parser = argparse.ArgumentParser(description="Simple monocular SLAM workflow")
    parser.add_argument("--input", required=True, type=Path, help="image folder or video file")
    parser.add_argument("--fx", required=True, type=float)
    parser.add_argument("--fy", required=True, type=float)
    parser.add_argument("--cx", required=True, type=float)
    parser.add_argument("--cy", required=True, type=float)
    parser.add_argument("--output", type=Path, default=Path("output"))
    args = parser.parse_args()

    pipeline = SlamPipeline(Camera(args.fx, args.fy, args.cx, args.cy))
    for i, frame in enumerate(read_frames(args.input)):
        pose = pipeline.process(frame)
        if i % 50 == 0:
            print(f"frame {i}: position {np.round(pose[:3, 3], 3)}")

    args.output.mkdir(parents=True, exist_ok=True)
    pipeline.save_trajectory(str(args.output / "trajectory.txt"))
    np.savetxt(args.output / "map_points.txt", pipeline.map.all_points(), fmt="%.6f")
    print(
        f"Processed {len(pipeline.trajectory)} frames, "
        f"{len(pipeline.map.keyframes)} keyframes, "
        f"{len(pipeline.map.all_points())} map points -> {args.output}/"
    )


if __name__ == "__main__":
    main()
