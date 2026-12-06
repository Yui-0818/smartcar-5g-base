#!/usr/bin/env python3
"""Non-blocking speech helper used by car_base HAL.

The C++ control loop forks this script; it must never be waited on by control.
Exit codes: 0 ok, 2 argument error, 3 no audio backend, 4 missing file.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from typing import Optional, Tuple


def detect_alsa_target() -> Tuple[Optional[str], Optional[str]]:
    """Return (alsa_device, card_index) preferring 3.5mm Headphones / USB over HDMI.

    Under `sudo`, root has no PulseAudio session and ALSA defaults to card 0 (vc4hdmi0),
    which fails with Unknown error 524 when no HDMI audio sink is connected.
    """
    aplay = shutil.which("aplay")
    if not aplay:
        return None, None
    try:
        out = subprocess.check_output([aplay, "-l"], stderr=subprocess.DEVNULL, text=True, timeout=3)
    except Exception:
        return None, None

    cards = []
    for line in out.splitlines():
        m = re.match(r"^card\s+(\d+):\s+(\S+)\s+\[([^\]]+)\],\s+device\s+(\d+):", line)
        if m:
            cards.append((m.group(1), m.group(2), m.group(3), m.group(4)))

    # Priority: Headphones (Pi 3.5mm jack) -> USB audio -> first non-HDMI card
    for card_idx, short_name, long_name, dev_idx in cards:
        if "headphone" in short_name.lower() or "headphone" in long_name.lower():
            return f"plughw:{card_idx},{dev_idx}", card_idx
    for card_idx, short_name, long_name, dev_idx in cards:
        if "usb" in short_name.lower() or "usb" in long_name.lower():
            return f"plughw:{card_idx},{dev_idx}", card_idx
    for card_idx, short_name, long_name, dev_idx in cards:
        if "hdmi" not in short_name.lower() and "hdmi" not in long_name.lower():
            return f"plughw:{card_idx},{dev_idx}", card_idx
    return None, None


def ensure_mixer_unmuted(card_idx: Optional[str]) -> None:
    amixer = shutil.which("amixer")
    if not amixer or not card_idx:
        return
    for ctrl in ("PCM", "Headphone", "Master", "Speaker"):
        try:
            res = subprocess.run(
                [amixer, "-q", "-c", card_idx, "sset", ctrl, "100%", "unmute"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
                timeout=2,
            )
            if res.returncode == 0:
                return
        except Exception:
            pass


def play_file_ffmpeg_aplay(path: str, alsa_dev: Optional[str]) -> bool:
    ffmpeg = shutil.which("ffmpeg")
    aplay = shutil.which("aplay")
    if not ffmpeg or not aplay:
        return False
    aplay_cmd = [aplay, "-q"]
    if alsa_dev:
        aplay_cmd.extend(["-D", alsa_dev])
    aplay_cmd.append("-")
    dec = None
    play = None
    try:
        dec = subprocess.Popen(
            [
                ffmpeg,
                "-loglevel",
                "error",
                "-i",
                path,
                "-af",
                "volume=14dB,alimiter=limit=0.98:attack=5:release=50",
                "-f",
                "wav",
                "-",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        play = subprocess.Popen(
            aplay_cmd,
            stdin=dec.stdout,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        if dec.stdout:
            dec.stdout.close()
        _, play_err = play.communicate(timeout=30)
        _, dec_err = dec.communicate(timeout=5)
        if play.returncode == 0 and dec.returncode == 0:
            return True
        if play_err:
            print(f"aplay failed: {play_err.decode(errors='ignore').strip()}", file=sys.stderr)
        if dec_err:
            print(f"ffmpeg failed: {dec_err.decode(errors='ignore').strip()}", file=sys.stderr)
        return False
    except Exception as exc:  # noqa: BLE001
        print(f"ffmpeg+aplay failed: {exc}", file=sys.stderr)
        for proc in (play, dec):
            if proc and proc.poll() is None:
                try:
                    proc.kill()
                except Exception:
                    pass
        return False


def play_file_pygame(path: str, alsa_dev: Optional[str]) -> bool:
    if alsa_dev:
        os.environ.setdefault("SDL_AUDIODRIVER", "alsa")
        os.environ.setdefault("AUDIODEV", alsa_dev)
    try:
        import pygame  # type: ignore
    except Exception:
        return False
    try:
        pygame.mixer.init()
        pygame.mixer.music.load(path)
        pygame.mixer.music.play()
        length = 0.0
        try:
            length = float(pygame.mixer.Sound(path).get_length())
        except Exception:
            length = 0.0
        max_wait = (length + 1.0) if length > 0.1 else 25.0
        deadline = time.time() + max(1.0, max_wait)
        while pygame.mixer.music.get_busy() and time.time() < deadline:
            time.sleep(0.05)
        pygame.mixer.quit()
        return True
    except Exception as exc:  # noqa: BLE001
        print(f"pygame failed: {exc}", file=sys.stderr)
        try:
            pygame.mixer.quit()
        except Exception:
            pass
        return False


def play_file_ffplay(path: str, alsa_dev: Optional[str]) -> bool:
    player = shutil.which("ffplay")
    if not player:
        return False
    env = os.environ.copy()
    if alsa_dev:
        env.setdefault("SDL_AUDIODRIVER", "alsa")
        env.setdefault("AUDIODEV", alsa_dev)
    try:
        result = subprocess.run(
            [player, "-nodisp", "-autoexit", "-loglevel", "error", path],
            env=env,
            check=False,
            timeout=30,
        )
        return result.returncode == 0
    except Exception as exc:  # noqa: BLE001
        print(f"ffplay failed: {exc}", file=sys.stderr)
        return False


def play_file_aplay(path: str, alsa_dev: Optional[str]) -> bool:
    player = shutil.which("aplay")
    if not player:
        return False
    cmd = [player, "-q"]
    if alsa_dev:
        cmd.extend(["-D", alsa_dev])
    cmd.append(path)
    try:
        result = subprocess.run(cmd, check=False, timeout=30)
        return result.returncode == 0
    except Exception as exc:  # noqa: BLE001
        print(f"aplay failed: {exc}", file=sys.stderr)
        return False


def speak_text(text: str) -> bool:
    for name in ("espeak-ng", "espeak"):
        engine = shutil.which(name)
        if not engine:
            continue
        try:
            voice = ["-v", "cmn" if name == "espeak-ng" else "zh"] if any("\u4e00" <= char <= "\u9fff" for char in text) else []
            result = subprocess.run([engine, *voice, "--", text], check=False, timeout=30)
            if result.returncode == 0:
                return True
        except Exception as exc:  # noqa: BLE001
            print(f"{name} failed: {exc}", file=sys.stderr)
    return False


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--file", default="")
    parser.add_argument("--text", default="")
    args = parser.parse_args()

    alsa_dev, card_idx = detect_alsa_target()
    ensure_mixer_unmuted(card_idx)

    if args.file:
        if not os.path.isfile(args.file):
            print(f"audio file not found: {args.file}", file=sys.stderr)
            return 4
        if (
            play_file_ffmpeg_aplay(args.file, alsa_dev)
            or play_file_pygame(args.file, alsa_dev)
            or play_file_ffplay(args.file, alsa_dev)
            or play_file_aplay(args.file, alsa_dev)
        ):
            return 0
        print("no audio player succeeded for file", file=sys.stderr)
        return 3

    if args.text:
        if speak_text(args.text):
            return 0
        print("no TTS backend succeeded", file=sys.stderr)
        return 3

    print("provide --file or --text", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
