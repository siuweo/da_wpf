"""Quy doi vat tu pixel sang toa do ROBOT (cam2robot.json) va gui cho GUI qua TCP (cong 7500).

Moi vat duoc gui DUNG 1 LAN, khi vat sap ra khoi ROI: lay frame cuoi cung vat con nam tron trong ROI
(vi tri moi nhat -> IPC du doan it nhat). GUI chuyen thanh lenh PICK; IPC tu tinh diem gap vat.

Quy doi 1 diem (u, v) tren MAT TREN cua vat cao h (mm so voi bang tai):
    Z_bang_tai(u, v) = 1 / (a*u + b*v + c)                    (mat phang plane_live.json)
    Z_mat_tren       = Z_bang_tai * (1 - (h + troi) / d)      (dao nguoc cong thuc chieu cao cua Detector)
    p_cam            = deproject(intrinsics mau, (u, v), Z_mat_tren)
    p_robot          = R @ p_cam + t                          (T trong cam2robot.json)

Goi tin (1 dong JSON):
    {"Device":"Camera","camera_detect_id":1,"track_id":7,"x":..,"y":..,"z":..,"theta":..,
     "vx":..,"vy":..,"age_ms":..,"h_mm":..,"len_mm":..,"wid_mm":..,"speed_mm_s":..}
  x, y      : tam vat (he robot, mm) tai thoi diem chup frame cuoi con nam tron trong ROI, da cong TRIM_MM.
              Lay tu duong thang khop qua tam THO (chua loc) cua moi frame trong ROI, KHONG dung tam da
              loc cua Tracker: bo loc hoc van toc luc vat dang di qua mep ROI (tam phan nhin thay chi
              chay ~1/2 toc do) nen vi tri loc bi tre roi duoi kip -> van toc khop bi cao ~3 %,
              robot toi truoc vat ~1 cm sau ~4 s.
  z         : Z gap = belt_z_mm + h + GRAB_DZ_MM (khong thap hon belt_z_mm + GRAB_MIN_ABOVE_BELT_MM),
              hoac SEND_Z_MM neu dat (Z co dinh)
  z_top     : Z mat tren vat = belt_z_mm + h (de doi chieu)
  theta     : goc 1 canh cua vat trong he robot + THETA_OFFSET_DEG, dua ve (-45, 45] (do).
              Vat vuong (khoi lap phuong): 2 canh vuong goc deu kep duoc -> chon canh gan theta = 0
              nhat, dung cu xoay toi da 45 do; canh "dai" do minAreaRect chon theo nhieu nen khong dung
  vx, vy    : van toc bang tai (mm/s, he robot) do tu cac vat da di qua. Chua do duoc -> khong gui,
              GUI dung Vx/Vy bang tai trong cai dat
  age_ms    : tu luc chup frame toi luc gui (GUI cong them do tre cua no)
"""

import json
import queue
import socket
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

# ====================== CAU HINH ======================
GUI_HOST, GUI_PORT = "127.0.0.1", 7500
DETECT_ID = 1               # camera_detect_id: loai vat (GUI chon nhanh IF theo so nay). Tam thoi co dinh
SEND_Z_MM = 25.0            # Z co dinh gui cho robot (mm), vd 130.0. None = tinh theo chieu cao vat (duoi)
GRAB_DZ_MM = 5.0            # Z gap so voi MAT TREN vat (mm): + = phia tren (bay ngang, chua gap), - = an xuong vat
GRAB_MIN_ABOVE_BELT_MM = 5.0  # Z gap khong bao gio thap hon mat bang tai + muc nay (bao ve khi do cao sai)
TRIM_MM = 0.0               # bu lech doc bang tai (mm, + = theo chieu bang tai chay). Chinh khi thu bam theo
THETA_OFFSET_DEG = 0.0      # goc kep = goc canh dai vat + muc nay
MARKER_MAX_MISSES = 4       # --aruco: khong doc duoc marker <= bay nhieu frame lien tiep -> cho, chua gui
MIN_INSIDE_FRAMES = 5       # vat phai nam tron trong ROI >= bay nhieu frame moi gui
SPEED_MIN_FRAMES = 10       # can >= bay nhieu frame cua 1 vat de do van toc bang tai
SPEED_ALPHA = 0.3           # lam muot van toc bang tai giua cac vat
SPEED_MAX_MM_S = 1000.0     # van toc do duoc ngoai [0, muc nay] -> bo
HIST_LEN = 90               # so frame giu lai moi vat de do van toc
MAX_SEND_AGE_MS = 2000.0    # goi cho gui qua lau (mat ket noi GUI) -> bo
INTR_TOL = 0.005            # intrinsics lech > 0.5 % so voi luc hieu chinh -> canh bao
PICK_LOG = Path(__file__).resolve().parent.parent / "pick_log.csv"   # 1 dong / vat gui di (debug truot Y)
ARUCO_LOG = PICK_LOG.with_name("aruco_log.csv")   # --aruco: 1 dong / vat, hinh chu nhat so voi marker
# ======================================================


def now_ms():
    return time.time() * 1000.0


def _long_side(w, h, a):
    """Hinh chu nhat OpenCV (w, h, goc) -> (dai, rong, goc canh dai trong (-90, 90])."""
    if w < h:
        w, h, a = h, w, a + 90.0
    return w, h, (a + 90.0) % 180.0 - 90.0


def _wrap90(deg):
    return (deg + 90.0) % 180.0 - 90.0


def _wrap45(deg):
    """Lech goc giua 2 canh cua hinh vuong (doi xung 90 do) -> [-45, 45)."""
    return float((deg + 45.0) % 90.0 - 45.0)


class GuiSender:
    """Luong rieng gui JSON cho GUI; tu ket noi lai, khong bao gio chan luong camera."""

    def __init__(self, host, port):
        self.host, self.port = host, port
        self.connected = False
        self.sent = 0
        self._q = queue.Queue(maxsize=100)
        self._sock = None
        self._last_err_log = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, msg, t_capture_ms):
        try:
            self._q.put_nowait((msg, t_capture_ms))
        except queue.Full:
            print("[ROBOT] Hang doi gui day - bo vat.")

    def _connect(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=1.0)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock, self.connected = s, True
            print(f"[ROBOT] Da ket noi GUI {self.host}:{self.port}")
            return True
        except OSError as exc:
            if time.time() - self._last_err_log > 10.0:
                print(f"[ROBOT] Chua ket noi duoc GUI {self.host}:{self.port} ({exc}) - GUI da mo chua?")
                self._last_err_log = time.time()
            return False

    def _run(self):
        while True:
            msg, t_capture = self._q.get()
            while True:
                age = now_ms() - t_capture
                if age > MAX_SEND_AGE_MS:
                    print(f"[ROBOT] Bo vat #{msg['track_id']}: khong gui duoc trong {age:.0f} ms.")
                    break
                if self._sock is None and not self._connect():
                    time.sleep(0.2)
                    continue
                msg["age_ms"] = round(max(0.0, age), 1)
                try:
                    self._sock.sendall((json.dumps(msg) + "\n").encode("utf-8"))
                    self.sent += 1
                    break
                except OSError as exc:
                    print(f"[ROBOT] Mat ket noi GUI ({exc}) - thu lai.")
                    self._sock.close()
                    self._sock, self.connected = None, False


class RobotLink:
    """Goi update() moi frame (luong camera). status() an toan goi tu luong khac."""

    def __init__(self, cal_path, host=GUI_HOST, port=GUI_PORT, trim_mm=TRIM_MM, send_z=SEND_Z_MM,
                 grab_dz=GRAB_DZ_MM, aruco=None, dry_run=False):
        """aruco: None | "pick" (vat = marker, do ObjectIsolator tim) | "compare" (do lech hinh chu nhat - marker).
        dry_run: tinh va in nhung KHONG gui cho GUI."""
        self.aruco, self.dry_run = aruco, dry_run
        self._aruco_now, self._aruco_last = [], None     # do lech frame nay (de ve) / ket qua vat gan nhat
        cal = json.loads(Path(cal_path).read_text(encoding="utf-8"))
        T = np.array(cal["T_cam_to_robot"], dtype=np.float64)
        self.R, self.t = T[:3, :3], T[:3, 3]
        d = np.array(cal["belt_dir"], dtype=np.float64)[:2]
        self.dir = d / np.linalg.norm(d)                 # chieu bang tai chay (XY robot, don vi)
        self.belt_z = float(cal["belt_z_mm"])
        self.cal_intr = cal.get("intrinsics")
        self.trim, self.send_z, self.grab_dz = float(trim_mm), send_z, float(grab_dz)
        self.intr = None
        self.speed = None                                # mm/s doc theo self.dir
        self._st = {}                                    # Track -> trang thai
        self._last = None
        self._lock = threading.Lock()
        self.sender = GuiSender(host, port)
        print(f"[ROBOT] {Path(cal_path).name}: RMS {cal.get('rms_mm', '?')} mm ({cal.get('time', '?')}), "
              f"bang tai ({self.dir[0]:+.3f}, {self.dir[1]:+.3f}), Z bang tai {self.belt_z:.1f} mm | "
              f"gui Z = {'%.1f (co dinh)' % send_z if send_z is not None else 'mat tren vat %+.1f mm' % self.grab_dz}, "
              f"trim {self.trim:+.1f} mm -> GUI {host}:{port}")

    # ------------------------------------------------------------------ hinh hoc
    def set_intrinsics(self, intr):
        """intr: rs.intrinsics (camera that) hoac dict pinhole {fx, fy, ppx, ppy} (phat lai video)."""
        self.intr = intr
        if isinstance(intr, dict):
            print("[ROBOT] CANH BAO: khong co intrinsics that (phat lai video) - dung pinhole xap xi.")
            return
        c = self.cal_intr
        if not c:
            return
        live = {"width": intr.width, "height": intr.height, "fx": intr.fx, "fy": intr.fy,
                "ppx": intr.ppx, "ppy": intr.ppy}
        bad = [k for k in ("width", "height") if live[k] != c[k]]
        bad += [k for k in ("fx", "fy", "ppx", "ppy") if abs(live[k] - c[k]) > INTR_TOL * c["fx"]]
        if bad:
            print(f"[ROBOT] CANH BAO: intrinsics khac luc hieu chinh ({', '.join(bad)}) - "
                  "cai dat camera da doi? Hieu chinh lai cam2robot.")

    def _deproject(self, u, v, z):
        if isinstance(self.intr, dict):
            i = self.intr
            return np.array([(u - i["ppx"]) / i["fx"] * z, (v - i["ppy"]) / i["fy"] * z, z])
        import pyrealsense2 as rs
        return np.array(rs.rs2_deproject_pixel_to_point(self.intr, [float(u), float(v)], float(z)))

    def to_robot(self, u, v, h, plane):
        """Diem tren mat tren vat (cao h mm) tai pixel (u, v) -> toa do robot (mm)."""
        (a, b, c), d, off = plane
        z = (1.0 - (h + off) / d) / (a * u + b * v + c)
        return self.R @ self._deproject(u, v, z) + self.t

    # ------------------------------------------------------------------ moi frame
    def update(self, tracks, plane, t_capture_ms, markers=None):
        """tracks: TAT CA vat dang theo doi (mh.Tracker.tracks); plane: (coef, d, troi) hoac None;
        t_capture_ms: thoi diem chup frame (time.time() * 1000); markers: ket qua MarkerReader.read() (--aruco)."""
        self._aruco_now = []
        if self.intr is None or plane is None:
            return
        for tr in tracks:
            st = self._st.setdefault(tr, {"inside": 0, "sent": False, "snap": None,
                                          "hist": deque(maxlen=HIST_LEN), "mk": deque(maxlen=HIST_LEN)})
            if markers and tr.misses == 0:
                self._match_marker(tr, st, markers, plane, t_capture_ms)
            if st["sent"]:
                continue
            fresh_inside = tr.misses == 0 and not tr.obj["border"]
            if fresh_inside:
                st["inside"] += 1
                st["marker"] = tr.obj.get("marker")
                st["snap"] = self._measure(tr, plane, t_capture_ms)
                # Tam THO cua frame nay (minAreaRect cua mask), khong qua bo loc alpha-beta
                (u_raw, v_raw), _, _ = tr.obj["rect"]
                p_raw = self.to_robot(u_raw, v_raw, st["snap"]["h"], plane)[:2]
                st["hist"].append((t_capture_ms / 1000.0, p_raw))
            elif 0 < tr.misses <= MARKER_MAX_MISSES and tr.obj.get("marker") is not None and not tr.obj["border"]:
                continue                                  # marker nhoe vai frame, vat van con trong ROI
            elif st["inside"] >= MIN_INSIDE_FRAMES:       # bat dau cham bien / mat dau -> dang ra khoi ROI
                self._send(tr.id, st)
        alive = set(tracks)
        for tr in [k for k in self._st if k not in alive]:
            st = self._st.pop(tr)
            if not st["sent"] and st["inside"] >= MIN_INSIDE_FRAMES:
                self._send(tr.id, st)

    # ------------------------------------------------------------------ debug ArUco
    def _match_marker(self, tr, st, markers, plane, t_ms):
        """Marker co tam nam trong hinh chu nhat cua vat -> do lech cua frame nay; luu lai neu vat con trong ROI."""
        (u, v), (w, h), _ = tr.obj["rect"]
        m = min(markers, key=lambda k: np.hypot(k["uv"][0] - u, k["uv"][1] - v))
        if np.hypot(m["uv"][0] - u, m["uv"][1] - v) > max(w, h) / 2:
            return
        z = m["xyz"][2]
        p = self.R @ m["xyz"] + self.t                              # y het lenh 'check'
        c = [self.R @ self._deproject(*q, z) + self.t for q in m["corners"]]
        e = (c[1] - c[0]) + (c[2] - c[3])                           # huong canh tren marker, he robot
        meas = self._measure(tr, plane, t_ms)
        box = self.to_robot(u, v, meas["h"], plane)[:2]
        s = {"t": t_ms / 1000.0, "id": m["id"], "xy": p[:2], "box": box, "theta": float(np.degrees(np.arctan2(e[1], e[0]))),
             "dtheta": _wrap45(meas["theta"] - np.degrees(np.arctan2(e[1], e[0]))),
             "dh": meas["h"] - (p[2] - self.belt_z)}
        self._aruco_now.append((tr.id, s, m, (u, v)))
        if not tr.obj["border"] and not st["sent"]:
            st["mk"].append(s)

    def _aruco_report(self, tid, st, t_end):
        """So sanh hinh chu nhat - marker cho 1 vat (in + ghi ARUCO_LOG). None neu thay marker qua it frame."""
        mk = list(st["mk"])
        if len(mk) < MIN_INSIDE_FRAMES:
            print(f"[ARUCO] Vat #{tid}: chi thay marker {len(mk)}/{len(st['hist'])} frame - khong so sanh duoc "
                  "(nhoe, loe sang, hoac khong co marker).")
            return None
        hist = [(s["t"], s["xy"]) for s in mk]
        xy = self._fit_position(hist, t_end)
        d = np.array([s["box"] - s["xy"] for s in mk])
        a0 = mk[-1]["theta"]                                        # trung vi goc quanh frame cuoi (doi xung 90 do)
        r = {"id": mk[-1]["id"], "n": len(mk), "frames": len(st["hist"]), "hist": hist, "xy": xy,
             "theta": a0 + float(np.median([_wrap45(s["theta"] - a0) for s in mk])),
             "d": d.mean(axis=0), "sd": d.std(axis=0), "dtheta": float(np.median([s["dtheta"] for s in mk])),
             "dh": float(np.median([s["dh"] for s in mk])), "v": self._belt_speed(hist), "v_box": self._belt_speed(st["hist"])}
        num = lambda x: "-" if x is None else f"{x:.1f}"
        print(f"[ARUCO] Vat #{tid} marker {r['id']} ({r['n']}/{r['frames']} frame): HOP - MARKER = "
              f"X {r['d'][0]:+.1f} (+-{r['sd'][0]:.1f})  Y {r['d'][1]:+.1f} (+-{r['sd'][1]:.1f}) mm, goc {r['dtheta']:+.1f} do, "
              f"cao {r['dh']:+.1f} mm | marker X {xy[0]:.1f} Y {xy[1]:.1f} | van toc hop {num(r['v_box'])} / marker {num(r['v'])} mm/s")
        try:
            new = not ARUCO_LOG.exists()
            with ARUCO_LOG.open("a", encoding="utf-8") as f:
                if new:
                    f.write("time,track_id,marker_id,mode,marker_x,marker_y,box_minus_marker_x,box_minus_marker_y,sd_x,sd_y,"
                            "dtheta_deg,dheight_mm,speed_box_mm_s,speed_marker_mm_s,marker_frames,box_frames\n")
                row = [*xy, *r["d"], *r["sd"], r["dtheta"], r["dh"], r["v_box"], r["v"]]
                f.write(",".join([time.strftime("%Y-%m-%d %H:%M:%S"), str(tid), str(r["id"]), self.aruco or "",
                                  *("" if x is None else f"{x:.2f}" for x in row), str(r["n"]), str(r["frames"])]) + "\n")
        except OSError as exc:
            print(f"[ARUCO] Khong ghi duoc {ARUCO_LOG.name}: {exc}")
        with self._lock:
            self._aruco_last = {"track_id": tid, "marker_id": r["id"], "dx": round(float(r["d"][0]), 2),
                                "dy": round(float(r["d"][1]), 2), "dtheta": round(r["dtheta"], 2)}
        return r

    def draw_aruco(self, img):
        """Ve marker (xanh duong), duong noi tam marker -> tam hop, va do lech (mm) cua frame nay len anh RGB."""
        import cv2
        for k, (tid, s, m, (u, v)) in enumerate(self._aruco_now):
            c = tuple(int(round(q)) for q in m["uv"])
            cv2.polylines(img, [m["corners"].round().astype(np.int32)], True, (255, 128, 0), 1)
            cv2.line(img, c, (int(round(u)), int(round(v))), (255, 128, 0), 1)
            cv2.drawMarker(img, c, (255, 128, 0), cv2.MARKER_CROSS, 11, 1)
            d = s["box"] - s["xy"]
            text = (f"#{tid} M{s['id']} X{s['xy'][0]:.1f} Y{s['xy'][1]:.1f} | HOP-MARKER X{d[0]:+.1f} Y{d[1]:+.1f} mm "
                    f"goc {s['dtheta']:+.1f}")
            for col, th in (((0, 0, 0), 3), ((255, 200, 0), 1)):
                cv2.putText(img, text, (10, 48 + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, th)

    def _measure(self, tr, plane, t_ms):
        h = tr.height_now()
        length, width, ang = _long_side(tr.w, tr.h, tr.a)
        c = np.array([tr.cx, tr.cy])
        e1 = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        e2 = np.array([-e1[1], e1[0]])
        p0 = self.to_robot(*c, h, plane)
        pl = self.to_robot(*(c + e1 * length / 2), h, plane) - self.to_robot(*(c - e1 * length / 2), h, plane)
        pw = self.to_robot(*(c + e2 * width / 2), h, plane) - self.to_robot(*(c - e2 * width / 2), h, plane)
        return {"xy": p0[:2], "theta": _wrap90(np.degrees(np.arctan2(pl[1], pl[0]))),
                "h": h, "len": float(np.hypot(*pl[:2])), "wid": float(np.hypot(*pw[:2])), "t_ms": t_ms}

    def _belt_speed(self, hist):
        """Van toc doc bang tai cua 1 vat (mm/s): do doc duong thang vi tri theo thoi gian."""
        if len(hist) < SPEED_MIN_FRAMES:
            return None
        t = np.array([h[0] for h in hist])
        s = np.array([h[1] @ self.dir for h in hist])
        if np.ptp(t) <= 0:
            return None
        k = float(np.polyfit(t - t[0], s, 1)[0])
        return k if 0.0 <= k <= SPEED_MAX_MM_S else None

    @staticmethod
    def _fit_position(hist, t_end):
        """Vi tri (XY robot) tai t_end tu duong thang khop qua cac tam tho. None neu qua it frame."""
        if len(hist) < MIN_INSIDE_FRAMES:
            return None
        t = np.array([h[0] for h in hist]) - t_end
        if np.ptp(t) <= 0:
            return None
        P = np.array([h[1] for h in hist])
        return np.array([np.polyfit(t, P[:, j], 1)[1] for j in range(2)])   # gia tri tai t = t_end

    def _send(self, tid, st):
        st["sent"] = True
        snap, hist = st["snap"], st["hist"]
        if self.aruco == "compare":
            self._aruco_report(tid, st, snap["t_ms"] / 1000.0)
        k = self._belt_speed(hist)
        if k is not None:
            self.speed = k if self.speed is None else self.speed + SPEED_ALPHA * (k - self.speed)
        xy_fit = self._fit_position(hist, snap["t_ms"] / 1000.0)
        xy = (xy_fit if xy_fit is not None else snap["xy"]) + self.trim * self.dir
        z_top = self.belt_z + snap["h"]
        z_floor = self.belt_z + GRAB_MIN_ABOVE_BELT_MM
        z = self.send_z if self.send_z is not None else z_top + self.grab_dz
        if z < z_floor:
            print(f"[ROBOT] CANH BAO vat #{tid}: Z gap {z:.1f} thap hon bang tai + {GRAB_MIN_ABOVE_BELT_MM:.0f} mm"
                  f" -> dung {z_floor:.1f} (cao vat {snap['h']:.1f} mm)")
            z = z_floor
        msg = {"Device": "Camera", "camera_detect_id": DETECT_ID, "track_id": tid,
               "x": round(float(xy[0]), 2), "y": round(float(xy[1]), 2), "z": round(float(z), 2),
               "z_top": round(float(z_top), 2),
               # (-45, 45]: vat vuong doi xung 90 do -> canh nao gan theta = 0 hon thi kep canh do
               "theta": -round(float(45.0 - (45.0 - (snap["theta"] + THETA_OFFSET_DEG)) % 90.0), 2),
               "h_mm": round(snap["h"], 1), "len_mm": round(snap["len"], 1), "wid_mm": round(snap["wid"], 1)}
        if self.speed is not None:
            v = self.speed * self.dir
            msg.update(vx=round(float(v[0]), 2), vy=round(float(v[1]), 2), speed_mm_s=round(self.speed, 1))
        if not self.dry_run:
            self.sender.send(msg, snap["t_ms"])
        speed = f"{self.speed:.1f} mm/s" if self.speed is not None else "chua do (GUI dung cai dat)"
        own = f"{k:.1f}" if k is not None else "-"
        head = ("KHONG gui (--no-robot)" if self.dry_run else "Gui") + ("" if st.get("marker") is None else f" MARKER {st['marker']}:")
        print(f"[ROBOT] {head} vat #{tid}: X {msg['x']:.1f} Y {msg['y']:.1f} Z {msg['z']:.1f} (mat tren {z_top:.1f}) "
              f"goc {msg['theta']:+.1f} | cao {snap['h']:.1f} mm, {snap['len']:.0f}x{snap['wid']:.0f} mm"
              f" | bang tai {speed} (vat nay {own} mm/s, {len(hist)} frame)")
        self._log_pick(tid, msg, k, len(hist), snap["t_ms"])
        with self._lock:
            self._last = dict(msg)

    def _log_pick(self, tid, msg, k_own, n_frames, t_capture_ms):
        """1 dong / vat vao PICK_LOG (debug truot Y): so sanh van toc vat nay voi van toc da gui."""
        try:
            new = not PICK_LOG.exists()
            with PICK_LOG.open("a", encoding="utf-8") as f:
                if new:
                    f.write("time,track_id,x,y,z,theta,speed_sent_mm_s,speed_part_mm_s,frames,send_delay_ms\n")
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')},{tid},{msg['x']},{msg['y']},{msg['z']},{msg['theta']},"
                        f"{'' if self.speed is None else round(self.speed, 2)},"
                        f"{'' if k_own is None else round(k_own, 2)},{n_frames},"
                        f"{round(now_ms() - t_capture_ms, 1)}\n")
        except OSError as exc:
            print(f"[ROBOT] Khong ghi duoc {PICK_LOG.name}: {exc}")

    def status(self):
        with self._lock:
            last, aruco = self._last, self._aruco_last
        return {"enabled": not self.dry_run, "aruco_mode": self.aruco, "aruco_last": aruco, "gui_connected": self.sender.connected, "sent": self.sender.sent,
                "belt_speed_mm_s": None if self.speed is None else round(self.speed, 1),
                "trim_mm": self.trim, "send_z": self.send_z, "grab_dz_mm": self.grab_dz,
                "belt_z_mm": self.belt_z, "last": last}
