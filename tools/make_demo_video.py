"""Build the 1-minute demo video: title card + simulation mission + real SO-101 ACT clip.

  run.bat tools\make_demo_video.py                                   (real clip missing -> placeholder card)
  run.bat tools\make_demo_video.py --real D:\act_eval.mp4 --real-start 5 --speed 2

The real clip is cut / sped up so the whole video stays under 60 s, scaled to 1280x720, audio dropped,
and labelled (with "Nx 배속" when --speed > 1, as the assignment requires).
"""
import argparse
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from frames_to_mp4 import find_ffmpeg  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FONT = "C\\:/Windows/Fonts/malgun.ttf"
ENC = ["-c:v", "libx264", "-crf", "20", "-preset", "medium", "-pix_fmt", "yuv420p", "-r", "30",
       "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv", "-an"]


def text_filter(tmp, name, text, size, y, box=False):
    p = os.path.join(tmp, name + ".txt")
    open(p, "w", encoding="utf-8").write(text)
    p = p.replace("\\", "/").replace(":", "\\:")
    b = ":box=1:boxcolor=black@0.6:boxborderw=10" if box else ""
    return f"drawtext=fontfile='{FONT}':textfile='{p}':fontcolor=white:fontsize={size}:x=(w-text_w)/2:y={y}{b}"


def probe_len(ff, path):
    out = subprocess.run([ff, "-i", path], capture_output=True, text=True, encoding="utf-8", errors="replace").stderr
    for line in out.splitlines():
        if "Duration:" in line:
            h, m, s = line.split("Duration:")[1].split(",")[0].strip().split(":")
            return int(h) * 3600 + int(m) * 60 + float(s)
    raise RuntimeError(f"cannot read duration of {path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default=os.path.join(ROOT, "docs", "demo", "sim_mission_I-01.mp4"))
    ap.add_argument("--real", default="", help="real robot clip (phone video etc.)")
    ap.add_argument("--real-start", type=float, default=0.0, help="seconds to skip at the start of the real clip")
    ap.add_argument("--speed", type=float, default=1.0, help="speed-up of the real clip (shown on screen when > 1)")
    ap.add_argument("--real-label", default="실물 SO-101 · ACT 정책 실행 (손목 카메라 1대)")
    ap.add_argument("--title", default="Isaac Sim Duckiebot + SO-101 통합 물류 시스템")
    ap.add_argument("--out", default=os.path.join(ROOT, "docs", "demo", "demo_1min.mp4"))
    ap.add_argument("--limit", type=float, default=59.5)
    a = ap.parse_args()

    ff = find_ffmpeg()
    if not ff:
        sys.exit("ffmpeg not found")
    tmp = tempfile.mkdtemp(prefix="demo_")
    title_len = 2.0
    sim_len = probe_len(ff, a.sim)
    real_slot = a.limit - title_len - sim_len
    print(f"title {title_len:.1f} s + simulation {sim_len:.1f} s -> {real_slot:.1f} s left for the real clip", flush=True)

    parts = []
    t = os.path.join(tmp, "p0_title.mp4")
    vf = ",".join([text_filter(tmp, "t1", a.title, 44, "h/2-70"),
                   text_filter(tmp, "t2", "1) 시뮬레이션 통합 미션 (1배속)   2) 실물 SO-101 ACT", 28, "h/2+10")])
    subprocess.run([ff, "-y", "-loglevel", "error", "-f", "lavfi", "-i", f"color=c=0x101820:s=1280x720:d={title_len}:r=30",
                    "-vf", vf] + ENC + [t], check=True)
    parts.append(t)

    t = os.path.join(tmp, "p1_sim.mp4")
    subprocess.run([ff, "-y", "-loglevel", "error", "-i", a.sim, "-vf", "scale=1280:720,setsar=1"] + ENC + [t], check=True)
    parts.append(t)

    t = os.path.join(tmp, "p2_real.mp4")
    if a.real:
        src_len = probe_len(ff, a.real) - a.real_start
        use = min(src_len, real_slot * a.speed)            # seconds of source footage that fit
        label = a.real_label + (f"   {a.speed:g}배속" if a.speed > 1 else "   1배속")
        vf = ",".join([f"setpts=PTS/{a.speed}",
                       "scale=1280:720:force_original_aspect_ratio=decrease", "pad=1280:720:(ow-iw)/2:(oh-ih)/2", "setsar=1",
                       text_filter(tmp, "r1", label, 30, 24, box=True)])
        subprocess.run([ff, "-y", "-loglevel", "error", "-ss", str(a.real_start), "-t", f"{use:.2f}", "-i", a.real,
                        "-vf", vf] + ENC + [t], check=True)
        if src_len > use + 0.1:
            print(f"real clip cut to {use:.1f} s of footage (raise --speed or --real-start to choose the part)", flush=True)
    else:
        vf = ",".join([text_filter(tmp, "r1", "실물 SO-101 ACT 실행 영상 자리", 44, "h/2-50"),
                       text_filter(tmp, "r2", f"(추가 예정 · 최대 {real_slot:.0f}초 · 배속 시 화면 표시)", 28, "h/2+20")])
        subprocess.run([ff, "-y", "-loglevel", "error", "-f", "lavfi", "-i",
                        f"color=c=0x303030:s=1280x720:d={real_slot:.2f}:r=30", "-vf", vf] + ENC + [t], check=True)
    parts.append(t)

    lst = os.path.join(tmp, "list.txt")
    open(lst, "w", encoding="utf-8").write("".join(f"file '{p.replace(os.sep, '/')}'\n" for p in parts))
    subprocess.run([ff, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy",
                    "-movflags", "+faststart", a.out], check=True)
    total = probe_len(ff, a.out)
    print(f"demo video: {a.out}  ({total:.1f} s){'  PLACEHOLDER for the real clip' if not a.real else ''}", flush=True)
    if total > 60.0:
        print("WARNING: longer than 60 s", flush=True)


if __name__ == "__main__":
    main()
