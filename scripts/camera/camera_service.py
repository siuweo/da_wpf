"""Camera service cho Intel RealSense D455 - TACH VAT tren bang tai, phat hinh anh cho GUI.

Mot tien trinh DUY NHAT so huu camera (D455 chi mo duoc boi 1 chuong trinh). Hinh anh duoc phat
dang MJPEG qua HTTP de GUI (Window > Camera) hoac trinh duyet xem truc tiep:

    http://<host>:7501/              trang xem thu trong trinh duyet
    http://<host>:7501/color.mjpg    RGB + vat dang theo doi (ROI, hinh chu nhat lam muot, id, chieu cao)
    http://<host>:7501/height.mjpg   ban do chieu cao so voi bang tai (vung ROI) + mask vat tho + vat dang theo doi
    GET  http://<host>:7501/status     trang thai (JSON): hieu chinh, do troi, vat dang trong ROI, vat vua di qua
    POST http://<host>:7501/calibrate  hieu chinh lai mat phang bang tai (bang tai phai TRONG)

Module:
  d455.py             mo camera (d455.json), anh mau 640x480 + depth align, thoi diem chup
  detection.py        mat phang bang tai, ban do chieu cao, tach + theo doi vat (Detector, Tracker), ROI
  object_isolation.py lam gon hinh chu nhat theo mau, hieu chinh theo yeu cau, ve, trang thai /status
  robot_link.py       quy doi sang toa do robot (cam2robot.json), gui vat cho GUI
  aruco_debug.py      --aruco: marker ArUco tren vat (debug)
Mat phang bang tai: scripts/plane_live.json (hieu chinh lai tu GUI: Camera > Hieu chinh bang tai).

Depth da duoc align theo RGB -> pixel (u, v) tren cac anh la cung mot diem.

Neu co cam2robot.json (calibrate_cam2robot.py fit): moi vat duoc quy doi sang toa do robot va gui
1 lan cho GUI (TCP 7500) khi sap ra khoi ROI - xem camera/robot_link.py. Khong co file / --no-robot: khong gui.

Cach chay (tu thu muc du an):
    python camera/camera_service.py                       # D455
    python camera/camera_service.py --host 0.0.0.0        # cho phep may khac trong mang xem
    python camera/camera_service.py --trim 10             # bu lech doc bang tai +10 mm khi gui cho robot
    python camera/camera_service.py --grab-dz -8          # Z gap = mat tren vat - 8 mm (mac dinh: GRAB_DZ_MM)
    python camera/camera_service.py --z 20                # Z co dinh 20 mm (<= 39.2, bo qua chieu cao vat)
    python camera/camera_service.py --aruco               # debug: tim vat bang MARKER ArUco dan tren vat, robot gap theo
                                                          # marker; vat khong co marker bi bo qua (camera/aruco_debug.py)
    python camera/camera_service.py --aruco compare       # debug: robot dung vat nhu thuong, chi do lech voi marker

Ctrl+C de dung.
"""

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import detection
from d455 import D455, D455_JSON, HEIGHT, ROOT, WIDTH, capture_time, now_ms
from object_isolation import ObjectIsolator
from robot_link import GRAB_DZ_MM, GUI_HOST, GUI_PORT, SEND_Z_MM, TRIM_MM, RobotLink

# ====================== CAU HINH ======================
JPEG_QUALITY = 80
HTTP_PORT = 7501
BOUNDARY = "frame"
PLANE_LIVE = ROOT / "plane_live.json"
CAL_FILE = ROOT / "cam2robot.json"
CHANNELS = ("color", "height")
TIME_REPORT_FRAMES = 300   # in dong [TIME] o frame dau va moi bay nhieu frame
# ======================================================


class FrameHub:
    """Giu frame JPEG moi nhat cua tung luong; cac client HTTP cho frame moi qua Condition."""

    def __init__(self, channels):
        self._cond = threading.Condition()
        self._jpeg = {c: None for c in channels}
        self._seq = 0
        self._clients = 0
        self.running = True

    @property
    def has_clients(self):
        return self._clients > 0

    def publish(self, frames):
        """frames: {channel: anh BGR}. Chi nen JPEG khi co nguoi xem."""
        if self._clients == 0:
            return
        encoded = {}
        for ch, img in frames.items():
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                encoded[ch] = buf.tobytes()
        with self._cond:
            self._jpeg.update(encoded)
            self._seq += 1
            self._cond.notify_all()

    def wait(self, channel, last_seq, timeout=2.0):
        """Tra ve (seq, jpeg) khi co frame moi hon last_seq; jpeg = None neu het thoi gian."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or not self.running, timeout)
            if self._seq == last_seq:
                return last_seq, None
            return self._seq, self._jpeg.get(channel)

    def add_client(self, delta):
        with self._cond:
            self._clients += delta

    def stop(self):
        with self._cond:
            self.running = False
            self._cond.notify_all()


INDEX_HTML = b"""<!doctype html><html><head><meta charset="utf-8"><title>D455 camera service</title>
<style>body{background:#1e1e1e;color:#ddd;font-family:sans-serif;margin:12px}
img{max-width:49%;border:1px solid #444;vertical-align:top}pre{font-size:12px}</style></head><body>
<p>D455 camera service - RGB + vat / Chieu cao (ROI)
 <button onclick="if(confirm('Bang tai phai TRONG (khong vat, khong tay). Hieu chinh?'))
 fetch('/calibrate',{method:'POST'}).then(r=>r.json()).then(j=>alert(j.msg))">Hieu chinh bang tai</button></p>
<img src="/color.mjpg"> <img src="/height.mjpg"><pre id="s"></pre>
<script>setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>
 document.getElementById('s').textContent=JSON.stringify(j,null,1)).catch(()=>{}),500)</script>
</body></html>"""


class Service:
    """Gan nguon anh, bo tach vat va HTTP. Bo tach vat duoc tao o frame dau (khi biet kich thuoc anh)."""

    def __init__(self, hub, plane_file, source, link=None):
        self.hub = hub
        self.plane_file = plane_file
        self.source = source
        self.link = link
        self.iso = None
        self.intr = None
        self.markers = None                  # aruco_debug.MarkerReader khi chay --aruco compare
        self.marker_objects = None           # aruco_debug.MarkerReader khi chay --aruco (marker = vat)
        self._iso_ready = threading.Event()

    def set_intrinsics(self, intr):
        self.intr = intr
        if self.iso is not None:
            self.iso.set_intrinsics(intr)
        if self.link is not None:
            self.link.set_intrinsics(intr)

    def on_frame(self, color, z_roi_mm, t_capture_ms):
        """color: BGR; z_roi_mm: depth (mm) vung ROI, NaN = khong hop le; t_capture_ms: thoi diem chup
        (time.time() * 1000)."""
        if self.iso is None:
            self.iso = ObjectIsolator(color.shape[:2], self.plane_file, self.source)
            self.iso.marker_reader = self.marker_objects
            if self.intr is not None:
                self.iso.set_intrinsics(self.intr)   # can cho phep bo mat ben (TOP_FACE)
            self._iso_ready.set()
        result = self.iso.process(z_roi_mm, color)   # color: lam gon hinh chu nhat theo mau
        if result is not None and self.link is not None:
            found = (self.markers.read(color, z_roi_mm, self.iso.sl, self.intr)
                     if self.markers is not None and self.intr is not None else None)
            self.link.update(self.iso.tracks(), self.iso.plane_model(), t_capture_ms, found)
        if self.hub.has_clients:
            frames = {"color": self.iso.draw(color, result), "height": self.iso.height_view(result)}
            if self.markers is not None and self.link is not None:
                self.link.draw_aruco(frames["color"])
            self.hub.publish(frames)

    def status(self):
        st = self.iso.status() if self.iso is not None else {"calibrated": False, "error": "Chua co frame"}
        st["robot"] = self.link.status() if self.link is not None else {"enabled": False}
        return st

    def calibrate(self):
        if not self._iso_ready.wait(3.0):
            return False, "Chua co frame tu camera."
        return self.iso.request_calibration()


def make_handler(hub, service):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):   # tat log moi request
            pass

        def send_json(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(INDEX_HTML)))
                self.end_headers()
                self.wfile.write(INDEX_HTML)
            elif path == "/status":
                self.send_json(200, service.status())
            elif path.endswith(".mjpg") and path[1:-5] in CHANNELS:
                self.stream(path[1:-5])
            else:
                self.send_error(404)

        def do_POST(self):
            path = self.path.split("?")[0]
            if path == "/calibrate":
                ok, msg = service.calibrate()
                self.send_json(202 if ok else 409, {"ok": ok, "msg": msg})
            else:
                self.send_error(404)

        def stream(self, channel):
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.end_headers()
            peer = f"{self.client_address[0]}:{self.client_address[1]}"
            print(f"[HTTP] {peer} xem luong {channel}")
            hub.add_client(+1)
            seq = -1
            try:
                while hub.running:
                    seq, jpeg = hub.wait(channel, seq)
                    if jpeg is None:
                        continue
                    self.wfile.write(
                        f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                        f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                hub.add_client(-1)
                print(f"[HTTP] {peer} ngat luong {channel}")

    return Handler


# ---------------------------------------------------------------------------
# Nguon anh: D455. Goi service.set_intrinsics(...) 1 lan roi service.on_frame(color_bgr, z_roi_mm, t_capture_ms)
# moi frame.
# ---------------------------------------------------------------------------
def run_realsense(hub, service, json_path):
    cam = D455(json_path, global_time=True)
    try:
        service.set_intrinsics(cam.intr)
        sl = detection.roi_slices((HEIGHT, WIDTH))
        print(f"ROI {detection.ROI}")
        n_frames, n_fallback = 0, 0
        while hub.running:
            f = cam.frames()
            if f is None:
                continue
            color_frame, depth_frame = f
            color = np.asanyarray(color_frame.get_data())
            z_roi = cam.depth_mm(depth_frame, sl)
            t_cap, src = capture_time(color_frame)
            n_frames += 1
            n_fallback += src != "global_time"
            if n_frames == 1 or n_frames % TIME_REPORT_FRAMES == 0:
                note = "" if src == "global_time" else " -> CANH BAO: age_ms thieu do tre camera (robot toi tre)"
                print(f"[TIME] timestamp {src} | tre chup->xu ly {now_ms() - t_cap:.0f} ms | "
                      f"fallback {n_fallback}/{n_frames} frame{note}")
            service.on_frame(color, z_roi, t_cap)
    finally:
        cam.close()


def main():
    ap = argparse.ArgumentParser(description="Tach vat tren bang tai bang D455, phat hinh anh cho GUI qua HTTP.")
    ap.add_argument("--host", default="127.0.0.1",
                    help="dia chi lang nghe (mac dinh 127.0.0.1; 0.0.0.0 = moi may trong mang)")
    ap.add_argument("--port", type=int, default=HTTP_PORT)
    ap.add_argument("--json", type=Path, default=D455_JSON, help="cau hinh D455 tu RealSense Viewer")
    ap.add_argument("--plane", type=Path, default=None,
                    help="file mat phang bang tai (mac dinh plane_live.json)")
    ap.add_argument("--cal", type=Path, default=CAL_FILE, help="ket qua hieu chinh camera -> robot")
    ap.add_argument("--gui", default=f"{GUI_HOST}:{GUI_PORT}", help="GUI nhan vat (HOST:PORT)")
    ap.add_argument("--trim", type=float, default=TRIM_MM, help="bu lech doc bang tai (mm, + = theo chieu chay)")
    ap.add_argument("--grab-dz", type=float, default=GRAB_DZ_MM,
                    help="Z gap so voi mat tren vat (mm): + = phia tren, - = an xuong vat")
    ap.add_argument("--z", type=float, default=SEND_Z_MM, help="Z co dinh gui cho robot (mm, <= 39.2; bo qua chieu cao vat)")
    ap.add_argument("--no-robot", action="store_true", help="khong gui vat cho GUI")
    ap.add_argument("--aruco", nargs="?", const="pick", choices=("pick", "compare"), default=None,
                    help="debug voi marker ArUco (ID 10-15) dan tren mat vat: pick (mac dinh) = marker la vat, robot gap "
                         "theo marker, vat khong co marker bi bo qua; compare = robot nhu thuong, chi do lech voi marker")
    args = ap.parse_args()

    plane = args.plane or PLANE_LIVE
    link = None
    if args.aruco == "compare" and not args.cal.exists():
        raise SystemExit(f"--aruco can {args.cal} (calibrate_cam2robot.py fit).")
    if args.no_robot and not args.aruco:
        print("[ROBOT] Tat gui vat cho GUI (--no-robot).")
    elif not args.cal.exists():
        print(f"[ROBOT] CANH BAO: chua co {args.cal} - KHONG gui vat cho GUI. Chay calibrate_cam2robot.py fit truoc.")
    else:
        host, _, port = args.gui.rpartition(":")
        link = RobotLink(args.cal, host or GUI_HOST, int(port), args.trim, args.z, args.grab_dz,
                         aruco=args.aruco, dry_run=args.no_robot)
    hub = FrameHub(CHANNELS)
    service = Service(hub, plane, "live D455", link)
    if args.aruco:
        from aruco_debug import MarkerReader
        if args.aruco == "pick":
            service.marker_objects = MarkerReader()
        else:
            service.markers = MarkerReader()
        print("[ARUCO] Debug marker: " + ("MARKER = VAT, robot gap theo marker (ID 10-15); vat khong co marker bi BO QUA."
                                          if args.aruco == "pick" else "chi so sanh, robot dung hinh chu nhat nhu cu."))
    server = ThreadingHTTPServer((args.host, args.port), make_handler(hub, service))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Camera service: http://{args.host}:{args.port}/  (Ctrl+C de dung)")

    try:
        run_realsense(hub, service, args.json)
    except KeyboardInterrupt:
        print("\nDung camera service.")
    finally:
        hub.stop()
        server.shutdown()


if __name__ == "__main__":
    main()
