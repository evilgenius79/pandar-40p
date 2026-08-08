#!/usr/bin/env python3
"""Checkerboard capture for camera intrinsics — phone-guided, auto-selecting.

    calib_capture.py --camera A [--corners 9x6] [--port 8082]
    calib_capture.py --camera B ...

One camera at a time, at the RECORDING configuration (3200x1200@15, keeper
half cropped -> 1600x1200), because intrinsics must be calibrated at the
resolution they will be used at.

Serves a live view on :8082 (open it on the phone, same as aiming). Every
frame is checked for the checkerboard; when found, drawn corners appear.
A frame is SAVED automatically when the board is (a) detected, (b) sharp
enough, and (c) in a part of the image not yet covered — the view shows a
coverage grid filling in. Move the board until the grid is full: near/far,
tilted toward each corner, and especially into the image corners, where
distortion is strongest and coverage matters most.

Frames land in ~/calib/<camera>/frame_NNN.png with a manifest. Run the
solver afterwards:  calib_solve.py ~/calib/A --square-mm <size>

Why corners matter more than count: 20 frames hugging the image centre
calibrate k1 badly and k2 not at all. The coverage gate exists so the
edges and corners get frames whether it feels natural or not.
"""
import argparse
import glob
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

KEEPER = {"A": ("/dev/video2", "L"), "B": ("/dev/video4", "R")}

state = {"jpeg": None, "saved": 0, "msg": "starting", "run": True}
lock = threading.Lock()

PAGE = """<!doctype html><html><head>
<meta name=viewport content="width=device-width, initial-scale=1">
<title>calib %s</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui}
img{width:100%%;display:block}.n{margin:8px;color:#888}</style></head><body>
<img src="/view.mjpg">
<p class=n>Fill the grid: move the board near/far, tilt it, and push it
into every corner of the image. Saved frames turn cells green.</p>
</body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", required=True, choices=["A", "B"])
    ap.add_argument("--corners", default="9x6",
                    help="INTERIOR corner grid, cols x rows")
    ap.add_argument("--port", type=int, default=8082)
    ap.add_argument("--outdir", default=None)
    ap.add_argument("--min-sharp", type=float, default=120.0,
                    help="Laplacian variance gate on the board region")
    ap.add_argument("--target", type=int, default=35,
                    help="stop suggesting after this many frames")
    ap.add_argument("--phase", choices=["area", "tilt"], default="area",
                    help="area: fill the coverage grid (face-on ok). "
                         "tilt: accept ONLY strongly tilted boards -- "
                         "face-on frames cannot separate focal length "
                         "from distance, and a set without tilts solves "
                         "to a wildly wrong fx (seen: 1013 vs true ~580)")
    a = ap.parse_args()

    cols, rows = (int(v) for v in a.corners.lower().split("x"))
    pattern = (cols, rows)
    outdir = a.outdir or os.path.expanduser(f"~/calib/{a.camera}")
    os.makedirs(outdir, exist_ok=True)
    existing = len(glob.glob(os.path.join(outdir, "frame_*.png")))
    if existing:
        print(f"note: {existing} frames already in {outdir}; adding to them")

    dev, keeper = KEEPER[a.camera]
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 3200)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1200)
    cap.set(cv2.CAP_PROP_FPS, 15)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # 4x4 coverage grid over the image; a cell is "covered" once a saved
    # board's corners have landed in it. Corners of the image are where
    # distortion lives, and are exactly where hand-held capture skimps.
    GRID = 4
    covered = np.zeros((GRID, GRID), bool)
    n_saved = existing
    last_save = 0.0

    def worker():
        nonlocal n_saved, last_save
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        while state["run"]:
            got, frame = cap.read()
            if not got:
                time.sleep(0.2)
                continue
            h, w = frame.shape[:2]
            half = w // 2
            frame = frame[:, :half] if keeper == "L" else frame[:, half:]
            frame = np.ascontiguousarray(frame)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            found, corners = cv2.findChessboardCorners(
                gray, pattern,
                cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
                + cv2.CALIB_CB_FAST_CHECK)

            msg = f"saved {n_saved}/{a.target}"
            if found:
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                           crit)
                cv2.drawChessboardCorners(frame, pattern, corners, found)
                x0, y0 = corners.min(axis=0).ravel()
                x1, y1 = corners.max(axis=0).ravel()
                sharp = cv2.Laplacian(
                    gray[int(y0):int(y1) + 1, int(x0):int(x1) + 1],
                    cv2.CV_64F).var()
                cells = set(
                    (min(GRID - 1, int(c[0][1] / gray.shape[0] * GRID)),
                     min(GRID - 1, int(c[0][0] / gray.shape[1] * GRID)))
                    for c in corners)
                new = [c for c in cells if not covered[c]]
                # perspective skew: how unequal opposite edges of the board
                # are. Face-on ~0; a good tilted pose reads 0.15+.
                cg = corners.reshape(rows, cols, 2)
                import numpy as _np
                top = _np.linalg.norm(cg[0, -1] - cg[0, 0])
                bot = _np.linalg.norm(cg[-1, -1] - cg[-1, 0])
                lef = _np.linalg.norm(cg[-1, 0] - cg[0, 0])
                rig = _np.linalg.norm(cg[-1, -1] - cg[0, -1])
                skew = (abs(top - bot) / max(top, bot)
                        + abs(lef - rig) / max(lef, rig))
                if a.phase == "tilt":
                    new = ["tilt"] if skew > 0.15 else []
                if sharp < a.min_sharp:
                    msg = f"board found, TOO BLURRY ({sharp:.0f}) — hold still"
                elif a.phase == "tilt" and skew <= 0.15:
                    msg = f"board found — TILT IT MORE (skew {skew:.2f}, need >0.15)"
                elif not new and n_saved >= 10:
                    msg = "board found — area already covered, move it"
                elif time.time() - last_save > 1.0:
                    fn = os.path.join(outdir, f"frame_{n_saved:03d}.png")
                    cv2.imwrite(fn, gray)
                    for c in cells:
                        covered[c] = True
                    n_saved += 1
                    last_save = time.time()
                    msg = f"SAVED {n_saved}  (sharp {sharp:.0f})"

            # coverage overlay
            gh, gw = frame.shape[0] // GRID, frame.shape[1] // GRID
            ov = frame.copy()
            for r in range(GRID):
                for c in range(GRID):
                    if covered[r, c]:
                        cv2.rectangle(ov, (c * gw, r * gh),
                                      ((c + 1) * gw, (r + 1) * gh),
                                      (60, 180, 60), -1)
            frame = cv2.addWeighted(ov, 0.18, frame, 0.82, 0)
            done = int(covered.sum())
            cv2.putText(frame, f"{msg}   coverage {done}/{GRID*GRID}",
                        (12, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                        (0, 220, 255), 2)
            small = cv2.resize(frame, (1066, 800))
            ok, buf = cv2.imencode(".jpg", small,
                                   [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with lock:
                    state["jpeg"] = buf.tobytes()
                    state["saved"] = n_saved
                    state["msg"] = msg

    threading.Thread(target=worker, daemon=True).start()

    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = (PAGE % a.camera).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/view.mjpg":
                self.send_response(200)
                self.send_header("Content-Type",
                                 "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                try:
                    while True:
                        with lock:
                            j = state["jpeg"]
                        if j:
                            self.wfile.write(
                                b"--f\r\nContent-Type: image/jpeg\r\n\r\n"
                                + j + b"\r\n")
                        time.sleep(0.08)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self.send_response(404)
            self.end_headers()

        def log_message(self, *args):
            pass

    manifest = {"camera": a.camera, "device": dev, "keeper": keeper,
                "pattern_interior_corners": [cols, rows],
                "capture_mode": "3200x1200@15 keeper crop 1600x1200"}
    with open(os.path.join(outdir, "manifest.json"), "w") as fh:
        json.dump(manifest, fh, indent=1)

    print(f"camera {a.camera} ({dev}, keeper {keeper}) -> {outdir}")
    print(f"phone view: http://100.117.193.108:{a.port}")
    try:
        ThreadingHTTPServer(("0.0.0.0", a.port), H).serve_forever()
    except KeyboardInterrupt:
        state["run"] = False
        print(f"\n{state['saved']} frames in {outdir}")


if __name__ == "__main__":
    main()
