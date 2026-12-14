"""Join numbered JPEG frames into an mp4.   run.bat tools\frames_to_mp4.py <frames_dir> <out.mp4> [fps]

Uses ffmpeg (H.264, yuv420p, BT.709 limited range tagged) when it is installed: OpenCV's own 'mp4v'
(MPEG-4 Part 2) file played back dark / washed out in some players. Falls back to OpenCV otherwise.
"""
import glob
import os
import shutil
import subprocess
import sys

import cv2

FFMPEG_FALLBACKS = glob.glob(os.path.expandvars(
    r"%LOCALAPPDATA%\Microsoft\WinGet\Packages\Gyan.FFmpeg*\*\bin\ffmpeg.exe"))


def find_ffmpeg():
    return shutil.which("ffmpeg") or (FFMPEG_FALLBACKS[0] if FFMPEG_FALLBACKS else None)


def join(frames_dir, out, fps=30.0):
    files = sorted(glob.glob(os.path.join(frames_dir, "*.jpg")))
    if not files:
        print("no frames in", frames_dir)
        return 0
    ff = find_ffmpeg()
    if ff:
        cmd = [ff, "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(frames_dir, "%06d.jpg"),
               "-vf", "scale=out_range=tv:out_color_matrix=bt709,format=yuv420p",
               "-c:v", "libx264", "-crf", "18", "-preset", "medium",
               "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv",
               "-movflags", "+faststart", out]
        subprocess.run(cmd, check=True)
        codec = "H.264 (ffmpeg)"
    else:
        h, w = cv2.imread(files[0]).shape[:2]
        vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        for f in files:
            vw.write(cv2.imread(f))
        vw.release()
        codec = "mp4v (OpenCV fallback)"
    print(f"video: {out} ({len(files)} frames, {len(files) / fps:.1f} s, {codec})", flush=True)
    return len(files)


if __name__ == "__main__":
    join(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 30.0)
