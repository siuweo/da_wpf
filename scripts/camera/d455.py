"""Mo camera Intel RealSense D455 - dung chung cho camera_service.py va calibrate_cam2robot.py.

Anh mau 640x480 + depth da align theo anh mau (pixel (u, v) tren 2 anh la cung 1 diem), nap cau hinh
d455.json (xuat tu RealSense Viewer) - phai GIONG luc hieu chinh. D455 chi mo duoc boi 1 chuong trinh.
Thoi gian: time.time() * 1000 (now_ms) - cung dong ho voi timestamp frame khi bat global time.
"""

import json
import time
from pathlib import Path

import numpy as np
import pyrealsense2 as rs

ROOT = Path(__file__).resolve().parent.parent      # scripts/ (d455.json, plane_live.json, cam2robot*.json)
D455_JSON = ROOT / "d455.json"

# ====================== CAU HINH ======================
WIDTH, HEIGHT, FPS = 640, 480, 30   # anh mau; depth align ve kich thuoc nay (ROI, mat phang, hieu chinh tinh theo no)
DEPTH_EXPOSURE_US = None            # None = theo d455.json. Vd 6000: tat auto, 6 ms (giam nhoe khi bang tai chay)
# ======================================================


def now_ms():
    return time.time() * 1000.0


def find_d455(ctx):
    for dev in ctx.query_devices():
        if "D455" in dev.get_info(rs.camera_info.name):
            return dev
    return None


def apply_json(dev, json_path):
    """Nap file cau hinh (xuat tu RealSense Viewer) vao camera. Tra ve (device, (w, h, fps) cua depth)."""
    cfg = json.loads(json_path.read_text())
    serial = dev.get_info(rs.camera_info.serial_number)
    adv = rs.rs400_advanced_mode(dev)
    if not adv.is_enabled():
        print("Bat advanced mode (camera se khoi dong lai vai giay)...")
        adv.toggle_advanced_mode(True)
        dev = None
        for _ in range(30):  # Doi camera ket noi lai
            time.sleep(1)
            for d in rs.context().query_devices():
                if d.get_info(rs.camera_info.serial_number) == serial:
                    dev = d
                    break
            if dev is not None:
                break
        if dev is None:
            raise RuntimeError("Camera khong ket noi lai sau khi bat advanced mode.")
        adv = rs.rs400_advanced_mode(dev)
    adv.load_json(json.dumps(cfg))
    viewer = cfg.get("viewer", {})
    stream = (int(viewer.get("stream-width", 848)), int(viewer.get("stream-height", 480)),
              int(viewer.get("stream-fps", 30)))
    print(f"Da nap {json_path.name} (fw {cfg.get('device', {}).get('fw version', '?')})")
    return dev, stream


def enable_global_time(dev):
    """Bat global_time_enabled tren moi sensor ho tro (timestamp frame theo dong ho may)."""
    for s in dev.query_sensors():
        name = s.get_info(rs.camera_info.name) if s.supports(rs.camera_info.name) else "?"
        if s.supports(rs.option.global_time_enabled):
            try:
                s.set_option(rs.option.global_time_enabled, 1)
                print(f"[TIME] {name}: global_time_enabled = {s.get_option(rs.option.global_time_enabled):.0f}")
            except RuntimeError as exc:
                print(f"[TIME] {name}: khong bat duoc global time ({exc})")
        else:
            print(f"[TIME] {name}: khong ho tro global_time_enabled")


def capture_time(frame):
    """(thoi diem chup ms, nguon): nguon = "global_time" | "fallback:<mien>" (lay luc nhan -> age_ms THIEU
    do tre chup -> nhan cua camera, robot toi tre)."""
    t_now = now_ms()
    domain = frame.get_frame_timestamp_domain()
    if domain == rs.timestamp_domain.global_time:
        t = frame.get_timestamp()
        if 0.0 <= t_now - t < 1000.0:
            return t, "global_time"
        return t_now, f"fallback:global_time lech {t_now - t:.0f} ms"
    return t_now, f"fallback:{domain}"


class D455:
    """D455 dang chay: mau WIDTH x HEIGHT + depth align theo mau. frames() moi frame, close() khi xong."""

    def __init__(self, json_path=D455_JSON, global_time=False):
        dev = find_d455(rs.context())
        if dev is None:
            raise SystemExit("Khong tim thay Intel RealSense D455. Kiem tra cap USB 3, nguon, driver - va tat "
                             "chuong trinh khac dang mo camera (camera_service.py / calibrate_cam2robot.py).")
        self.depth_mode = (WIDTH, HEIGHT, FPS)
        if json_path is not None and Path(json_path).exists():
            dev, self.depth_mode = apply_json(dev, Path(json_path))
        else:
            print(f"CANH BAO: khong co {json_path} - dung cai dat mac dinh cua camera"
                  " (phai giong luc hieu chinh mat phang).")
        self.serial = dev.get_info(rs.camera_info.serial_number)
        if DEPTH_EXPOSURE_US is not None:
            sensor = dev.first_depth_sensor()
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            sensor.set_option(rs.option.exposure, float(DEPTH_EXPOSURE_US))
        if global_time:
            enable_global_time(dev)

        dw, dh, dfps = self.depth_mode
        config = rs.config()
        config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
        config.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, dfps)
        self.pipeline = rs.pipeline()
        profile = self.pipeline.start(config)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.to_mm = np.float32(self.depth_scale * 1000.0)
        self.intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.align = rs.align(rs.stream.color)
        print(f"D455 S/N {self.serial}: RGB {WIDTH}x{HEIGHT}@{FPS}, depth {dw}x{dh}@{dfps} -> align ve RGB, "
              f"depth scale {self.depth_scale} m | fx {self.intr.fx:.1f} fy {self.intr.fy:.1f} "
              f"c ({self.intr.ppx:.1f}, {self.intr.ppy:.1f})")

    def frames(self):
        """(color_frame, depth_frame) da align, hoac None neu thieu 1 trong 2."""
        frames = self.align.process(self.pipeline.wait_for_frames(timeout_ms=5000))
        c, d = frames.get_color_frame(), frames.get_depth_frame()
        return (c, d) if c and d else None

    def depth_mm(self, depth_frame, sl=None):
        """Depth (mm, float32) ca frame hoac vung sl = (slice_y, slice_x); 0 = khong hop le -> NaN."""
        z16 = np.asanyarray(depth_frame.get_data())
        if sl is not None:
            z16 = z16[sl]
        z = z16.astype(np.float32) * self.to_mm
        z[z16 == 0] = np.nan
        return z

    def close(self):
        self.pipeline.stop()
