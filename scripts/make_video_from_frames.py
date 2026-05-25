#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import shutil
import subprocess
from pathlib import Path

from PIL import Image


def collect_frames(input_dir: Path, prefix: str):
    frames = sorted(input_dir.glob(f"{prefix}*.png"))
    if not frames:
        raise FileNotFoundError(f"No frames found: {input_dir}/{prefix}*.png")
    return frames


def read_rgb(path: Path, size=None):
    img = Image.open(path).convert("RGB")
    if size is not None and img.size != size:
        img = img.resize(size, Image.BICUBIC)
    return img


def make_gif(frames, output: Path, fps: int, size=None):
    duration_ms = int(1000 / fps)

    images = []
    for p in frames:
        images.append(read_rgb(p, size=size))

    output.parent.mkdir(parents=True, exist_ok=True)

    images[0].save(
        output,
        save_all=True,
        append_images=images[1:],
        duration=duration_ms,
        loop=0,
        optimize=False,
    )

    print(f"[OK] GIF saved: {output}")


def make_video_with_ffmpeg(frames, output: Path, fps: int, codec: str, size=None):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("ffmpeg not found in PATH")

    first = read_rgb(frames[0], size=size)
    width, height = first.size

    # 宽高必须是偶数，否则部分播放器容易花屏
    width = width // 2 * 2
    height = height // 2 * 2
    size = (width, height)

    if output.suffix.lower() == ".avi":
        video_args = [
            "-c:v", "mjpeg",
            "-q:v", "3",
            "-pix_fmt", "yuvj420p",
        ]
    else:
        # 优先生成更兼容的 mp4
        if codec == "mpeg4":
            video_args = [
                "-c:v", "mpeg4",
                "-q:v", "3",
                "-pix_fmt", "yuv420p",
            ]
        elif codec == "libx264":
            video_args = [
                "-c:v", "libx264",
                "-preset", "medium",
                "-crf", "18",
                "-pix_fmt", "yuv420p",
            ]
        else:
            raise ValueError(f"Unsupported codec: {codec}")

    cmd = [
        ffmpeg,
        "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{width}x{height}",
        "-r", str(fps),
        "-i", "-",
        "-an",
        *video_args,
        str(output),
    ]

    output.parent.mkdir(parents=True, exist_ok=True)

    print("[INFO] frames:", len(frames))
    print("[INFO] size:", width, height)
    print("[INFO] fps:", fps)
    print("[INFO] output:", output)
    print("[INFO] ffmpeg cmd:", " ".join(cmd))

    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )

    try:
        for i, p in enumerate(frames):
            img = read_rgb(p, size=size)
            proc.stdin.write(img.tobytes())

            if i % 20 == 0:
                print(f"[INFO] wrote frame {i + 1}/{len(frames)}: {p.name}")

        proc.stdin.close()
        proc.stdin = None

        stdout, stderr = proc.communicate(timeout=120)

        if proc.returncode != 0:
            print(stderr.decode("utf-8", errors="ignore"))
            raise RuntimeError(f"ffmpeg failed with code {proc.returncode}")

    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
        raise

    print(f"[OK] Video saved: {output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input_dir", required=True)
    parser.add_argument("--prefix", default="frame_")
    parser.add_argument("--output", required=True)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--codec", default="mpeg4", choices=["mpeg4", "libx264"])
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)

    args = parser.parse_args()

    input_dir = Path(args.input_dir)
    output = Path(args.output)

    frames = collect_frames(input_dir, args.prefix)

    size = (args.width, args.height)

    if output.suffix.lower() == ".gif":
        make_gif(frames, output, fps=args.fps, size=size)
    else:
        make_video_with_ffmpeg(
            frames,
            output,
            fps=args.fps,
            codec=args.codec,
            size=size,
        )


if __name__ == "__main__":
    main()
