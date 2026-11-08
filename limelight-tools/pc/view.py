#!/usr/bin/env python3
"""
PC-side viewer for the Bumblebee Limelight ball pipelines.

STATUS: UNTESTED - no Limelight was connected when this was written.

Cycles the Limelight through pipelines 5 (RED), 6 (BLUE), 7 (YELLOW) over the REST API,
reads /results after each switch, and draws every reported color target on the live MJPEG
frame with a color-coded marker, label and center coordinates.

    pip install opencv-python numpy
    python3 view.py [--ip 172.29.0.1] [--settle 0.12] [--dump]

Targets are placed using tx/ty (degrees) and the LL3A field of view so the overlay is
independent of the stream's resolution. Press q to quit.
"""
import argparse
import json
import math
import sys
import time
import urllib.request

import cv2
import numpy as np

PIPELINES = {5: ("RED", (0, 0, 255)), 6: ("BLUE", (255, 96, 0)), 7: ("YELLOW", (0, 220, 255))}
HFOV_DEG, VFOV_DEG = 54.5, 42.0   # Limelight 3A published FOV; check http://IP:5807/hwreport


def http(url, method="GET", timeout=1.0):
    req = urllib.request.Request(url, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def get_results(ip):
    return json.loads(http(f"http://{ip}:5807/results"))


def switch_pipeline(ip, index):
    http(f"http://{ip}:5807/pipeline-switch?index={index}", method="POST")


def color_targets(results):
    """Return list of (tx, ty, ta, corners) for color-pipeline targets in a /results JSON."""
    # Limelight JSON: color/retro results live under "Retro" (some firmwares wrap in "Results").
    r = results.get("Results", results)
    out = []
    for i, t in enumerate(r.get("Retro", [])):
        # Observed on hardware: per-target "ta" is 0; the frame-level ta holds the primary target's area.
        ta = t.get("ta", 0.0) or (r.get("ta", 0.0) if i == 0 else 0.0)
        out.append((t.get("tx", 0.0), t.get("ty", 0.0), ta, t.get("pts", [])))
    return out, r.get("pID", -1), r.get("v", 0)


def deg_to_px(tx, ty, w, h):
    fx = (w / 2) / math.tan(math.radians(HFOV_DEG / 2))
    fy = (h / 2) / math.tan(math.radians(VFOV_DEG / 2))
    return int(w / 2 + fx * math.tan(math.radians(tx))), int(h / 2 - fy * math.tan(math.radians(ty)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="172.29.0.1")
    ap.add_argument("--settle", type=float, default=0.12, help="seconds to wait after a pipeline switch")
    ap.add_argument("--dump", action="store_true", help="print raw /results JSON for each pipeline")
    args = ap.parse_args()

    try:
        status = json.loads(http(f"http://{args.ip}:5807/status"))
        print("Connected:", status.get("name", "?"), "fps", status.get("fps"), "pipeline", status.get("pipelineIndex"))
    except Exception as e:
        sys.exit(f"Cannot reach Limelight at {args.ip}: {e}\nIs it plugged in via USB-C? Try: ping {args.ip}")

    cap = cv2.VideoCapture(f"http://{args.ip}:5800/stream.mjpg")
    if not cap.isOpened():
        sys.exit("Could not open MJPEG stream on port 5800")

    latest = {}   # pipeline index -> list of targets from its last read
    while True:
        for idx, (name, bgr) in PIPELINES.items():
            try:
                switch_pipeline(args.ip, idx)
                deadline = time.time() + 0.5
                while time.time() < deadline:
                    res = get_results(args.ip)
                    targets, pid, valid = color_targets(res)
                    if pid == idx:
                        break
                    time.sleep(0.01)
                time.sleep(args.settle)
                res = get_results(args.ip)
                targets, pid, valid = color_targets(res)
                latest[idx] = targets if pid == idx else []
                if args.dump:
                    print(f"[{name}] pID={pid} v={valid} n={len(targets)}", json.dumps(res)[:400])
            except Exception as e:
                latest[idx] = []
                print(f"[{name}] error: {e}")

            ok, frame = cap.read()
            if not ok:
                continue
            h, w = frame.shape[:2]
            cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
            total = 0
            for pidx, tlist in latest.items():
                cname, cbgr = PIPELINES[pidx]
                for tx, ty, ta, pts in tlist:
                    total += 1
                    cx, cy = deg_to_px(tx, ty, w, h)
                    radius = max(6, int(math.sqrt(ta / 100.0 * w * h / math.pi)))
                    cv2.circle(frame, (cx, cy), radius, cbgr, 2)
                    cv2.circle(frame, (cx, cy), 3, cbgr, -1)
                    cv2.putText(frame, f"{cname} ({cx},{cy}) tx={tx:.1f} ta={ta:.2f}",
                                (max(0, cx - radius), max(12, cy - radius - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, cbgr, 1, cv2.LINE_AA)
            cv2.putText(frame, f"balls: {total}   (q to quit)", (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.imshow("Bumblebee Limelight balls", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                cap.release()
                cv2.destroyAllWindows()
                return


if __name__ == "__main__":
    main()
