#!/usr/bin/env python3
"""cam_check.py —— 车端相机曝光/画质开机自检（只读采集，不碰 GPIO）。

用途：实车测试开始前确认 XWF（循迹）与 H65（云台图传）的曝光/增益/亮度是否合适，
并给出亮度分布、过曝/欠曝比例、锐度（拉普拉斯方差）和实测帧率。

用法（车端，可用 sudo 之外的用户跑；相机未被 car_runner 占用时）：
  python3 cam_check.py --label xwf \
      --device /dev/video0 \
      --width 640 --height 480 --fps 30 --frames 60 --json

判读建议（当前项目口径）：
  mean 55~150、clip_high < 3%、clip_low < 10%、fps >= 0.9*请求值 视为可用；
  mean < 40 说明欠曝（提高 exposure_absolute 或 gain），mean > 170 或 clip_high > 6%
  说明过曝（降低 exposure_absolute / gain），会直接抬高循迹阈值误检率。

曝光扫描用法（与 car_runner 同一条路径：先开相机、再写控制，因为驱动 open 会重置曝光）：
  python3 cam_check.py --label exp300 --device "$XWF" --fps 30 --frames 60 \
      --set-ctrl 'auto_exposure=1,exposure_time_absolute=300,gain=63,brightness=10,gamma=180,sharpness=8' \
      --save-frame /tmp/exp300.jpg --json
"""

import argparse
import json
import subprocess
import sys
import time

import cv2
import numpy as np


def apply_v4l2_controls(device: str, controls: str) -> str:
    """在 open 之后写 V4L2 控制（驱动 open 时会把曝光/增益重置成默认，必须先开后写）。

    返回 v4l2-ctl 的输出（成功时为空），失败信息原样带回报告。
    """
    if not controls:
        return ""
    try:
        result = subprocess.run(
            ["v4l2-ctl", "-d", device, "--set-ctrl=" + controls],
            capture_output=True,
            text=True,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError) as error:
        return f"v4l2-ctl failed: {error}"
    if result.returncode != 0:
        return (result.stderr or result.stdout).strip() or f"v4l2-ctl exit {result.returncode}"
    return ""


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="camera exposure / quality pre-flight check")
    parser.add_argument("--device", required=True, help="V4L2 device path")
    parser.add_argument("--label", default="cam", help="label for the report")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--frames", type=int, default=60, help="frames to grab (default 60)")
    parser.add_argument("--warmup", type=int, default=10, help="frames to discard first")
    parser.add_argument(
        "--set-ctrl",
        default="",
        help="V4L2 controls applied AFTER opening, e.g. "
        "'auto_exposure=1,exposure_time_absolute=300,gain=63'",
    )
    parser.add_argument(
        "--settle", type=int, default=10, help="frames to discard after --set-ctrl (default 10)"
    )
    parser.add_argument("--save-frame", default="", help="save the last grabbed frame as JPEG")
    parser.add_argument("--json", action="store_true", help="print one JSON line")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        print(f"ERROR cannot open {args.device}", file=sys.stderr)
        return 2
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, args.fps)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 4)

    for _ in range(args.warmup):
        capture.read()

    control_error = apply_v4l2_controls(args.device, args.set_ctrl)
    if args.set_ctrl:
        # 换完参数后驱动缓冲里还是旧曝光的帧，多丢几帧再计时/统计。
        for _ in range(max(0, args.settle)):
            capture.read()

    grabbed = 0
    frames = []
    stamps = []
    t_begin = time.monotonic()
    deadline = t_begin + max(6.0, args.frames / max(args.fps, 1.0) * 3.0)
    while grabbed < args.frames and time.monotonic() < deadline:
        ok, frame = capture.read()
        if not ok or frame is None:
            continue
        stamps.append(time.monotonic())
        frames.append(frame)
        grabbed += 1
    t_end = time.monotonic()

    report = {
        "label": args.label,
        "device": args.device,
        "requested": {
            "width": args.width,
            "height": args.height,
            "fps": args.fps,
            "fourcc": "MJPG",
        },
        "actual": {
            "width": int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps_setting": float(capture.get(cv2.CAP_PROP_FPS)),
            "frames": grabbed,
            "elapsed_s": round(t_end - t_begin, 3),
        },
        "applied_ctrl": args.set_ctrl,
        "ctrl_error": control_error,
        "ok": False,
    }
    capture.release()

    if args.save_frame and frames:
        try:
            cv2.imwrite(args.save_frame, frames[-1])
            report["saved_frame"] = args.save_frame
        except cv2.error as error:
            report["saved_frame_error"] = str(error)

    if grabbed < max(5, args.frames // 2):
        report["error"] = "too few frames"
        print(json.dumps(report, ensure_ascii=False) if args.json else report)
        return 1

    if len(stamps) >= 2:
        intervals = np.diff(np.array(stamps))
        report["actual"]["fps_measured"] = round(float(1.0 / np.median(intervals)), 2)
        report["actual"]["fps_p10"] = round(float(1.0 / np.percentile(intervals, 90)), 2)

    means = []
    clip_high = []
    clip_low = []
    sharpness = []
    lower_band = []
    for frame in frames:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        means.append(float(gray.mean()))
        clip_high.append(float((gray >= 250).mean() * 100.0))
        clip_low.append(float((gray <= 5).mean() * 100.0))
        sharpness.append(float(cv2.Laplacian(gray, cv2.CV_64F).var()))
        # 循迹真正使用的下 2/3 画面
        band = gray[int(gray.shape[0] * 0.35):, :]
        lower_band.append(float(band.mean()))

    def stat(values):
        arr = np.array(values, dtype=np.float64)
        return {
            "mean": round(float(arr.mean()), 2),
            "p05": round(float(np.percentile(arr, 5)), 2),
            "p95": round(float(np.percentile(arr, 95)), 2),
            "std": round(float(arr.std()), 2),
        }

    mean_luma = stat(means)["mean"]
    report["luma"] = stat(means)
    report["lower_band_mean"] = round(float(np.mean(lower_band)), 2)
    report["clip_high_pct"] = round(float(np.mean(clip_high)), 2)
    report["clip_low_pct"] = round(float(np.mean(clip_low)), 2)
    report["sharpness_var"] = round(float(np.median(sharpness)), 1)

    findings = []
    if control_error:
        findings.append("v4l2 control write failed: " + control_error)
    if mean_luma < 40:
        findings.append("underexposed: raise exposure_absolute or gain")
    if mean_luma > 170 or report["clip_high_pct"] > 6.0:
        findings.append("overexposed: lower exposure_absolute or gain")
    if report["clip_low_pct"] > 10.0:
        findings.append("large dark area: check lens cap / lighting")
    measured = report["actual"].get("fps_measured", 0.0)
    if measured and measured < 0.9 * args.fps:
        findings.append(f"fps {measured} below 90% of requested {args.fps}")
    if report["sharpness_var"] < 40.0:
        findings.append("low sharpness (blur): check focus / seal")
    report["findings"] = findings
    report["ok"] = not findings

    if args.json:
        print(json.dumps(report, ensure_ascii=False))
    else:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
