"""Tach vat tren bang tai (object isolation) cho camera service.

Dung nguyen bo xu ly cua max_height.py (thu muc goc du an - KHONG sua file do), giong live_max_height.py:
  mh.Detector : mat phang bang tai co dinh -> ban do chieu cao -> tung vat (dinh cao, hinh chu nhat xoay,
                cham bien ROI)
  mh.Tracker  : ghep vat qua cac frame -> id on dinh, hinh chu nhat + chieu cao lam muot,
                1 dong tong ket khi vat di qua
Lop nay them:
  * hieu chinh theo yeu cau tu GUI (luong HTTP goi request_calibration(), luong camera thuc hien),
  * ve len anh RGB + ban do chieu cao de xem tren GUI,
  * trang thai (JSON) cho GET /status.

Toa do o day van la PIXEL anh mau (depth da align theo RGB) + chieu cao (mm) so voi bang tai.
Quy doi sang toa do robot va gui cho GUI: camera/robot_link.py.
"""

import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent      # thu muc du an (chua max_height.py, plane*.json)
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
import max_height as mh  # noqa: E402

CALIB_FRAMES = 30          # so frame gom khi hieu chinh (giong live_max_height.py)
HEIGHT_VIS_SCALE = 2       # phong to ban do chieu cao (ROI nho) cho de nhin tren GUI
PASSED_KEEP = 20           # so vat da di qua giu lai trong /status

# ---- Lam gon hinh chu nhat bang mau (color masking) ----
# Depth quyet dinh CO vat va vat o DAU; mau quyet dinh VIEN vat. Mask depth gom ca bong stereo / canh depth
# -> hinh chu nhat to hon vat that. Trong 1 cua so nho quanh mask depth, pixel nao KHAC mau bang tai = vat.
# Mau bang tai (Lab a,b) tu hoc tu cac pixel ma depth bao la mat bang tai -> khong can hieu chinh them,
# tu bam theo anh sang. Khong dat duoc dieu kien -> giu hinh chu nhat depth (mask_src = "depth").
COLOR_REFINE = True        # False = chi dung depth nhu cu
COLOR_MARGIN_PX = 6        # cua so tim = mask depth no rong bay nhieu pixel
COLOR_SIGMA = 5.0          # khac mau bang tai > bay nhieu do lech chuan (Mahalanobis tren a,b) -> vat
COLOR_MIN_DAB = 8.0        # ... VA cach mau bang tai >= bay nhieu don vi Lab (chong nhieu khi bang tai rat deu mau)
COLOR_COV_FLOOR = 1.0      # cong vao hiep phuong sai (don vi Lab^2) de nguong khong qua sat
COLOR_MODEL_ALPHA = 0.05   # toc do bam mau bang tai (EMA moi frame)
COLOR_MIN_SAMPLES = 500    # can it nhat bay nhieu pixel mat bang tai de cap nhat mau
GLARE_L = 200              # pixel sang (L 0..255) ...
GLARE_CHROMA = 10.0        # ... va gan trang/xam (do bao hoa Lab < muc nay) = loe sang tren bang tai PVC
COLOR_MIN_FRAC = 0.5       # mask mau phai >= ti le nay cua phan "cao" (depth) cua vat, neu khong -> dung depth
COLOR_MAX_GROW = 1.3       # mask mau khong duoc lon hon mask depth qua ti le nay (lan sang bang tai) -> dung depth

# ---- Chi lay MAT TREN cua vat (bo mat ben) - xem _top_face() ----
TOP_FACE = False           # True = bo mat ben; False = hinh chu nhat bao ca mat ben (nhu truoc 2026-12-17)
TOP_LEVEL_FRAC = 0.7       # h mat tren = trung vi cac pixel cao hon ti le nay cua dinh
TOP_CORE_TOL_MM = 4.0      # pixel depth cao hon (h - muc nay) = chac chan mat tren, dung de kiem tra
TOP_MIN_CORE = 0.85        # mat tren tinh ra phai chua >= ti le nay cua cac pixel do, neu khong -> giu ca vien mau


def _long_side(w, h, a):
    """Hinh chu nhat OpenCV (w, h, goc) -> (dai, rong, goc canh dai trong (-90, 90])."""
    if w < h:
        w, h, a = h, w, a + 90.0
    return w, h, (a + 90.0) % 180.0 - 90.0


def _fill_holes(mask):
    """Lap lo ben trong (vd. diem loe sang tren mat vat), KHONG lam gon vien (khac mh.fill_holes)."""
    m = mask.astype(np.uint8)
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    out = np.zeros_like(m)
    if contours:
        cv2.drawContours(out, contours, -1, 1, thickness=cv2.FILLED)
    return out > 0


class BeltColorModel:
    """Mau bang tai tren kenh Lab a,b (trung binh + hiep phuong sai), hoc tu pixel mat bang tai moi frame."""

    def __init__(self):
        self.mean = None
        self.cov = None
        self.inv = None

    @property
    def ready(self):
        return self.inv is not None

    def update(self, ab, surf):
        """ab: (h, w, 2) float32 (a, b lech 128); surf: mask pixel chac chan la mat bang tai."""
        s = ab[surf][::7]
        if len(s) < COLOR_MIN_SAMPLES:
            return
        m = s.mean(axis=0)
        c = np.cov(s.T)
        if self.mean is None:
            self.mean, self.cov = m, c
        else:
            self.mean = self.mean + COLOR_MODEL_ALPHA * (m - self.mean)
            self.cov = self.cov + COLOR_MODEL_ALPHA * (c - self.cov)
        self.inv = np.linalg.inv(self.cov + COLOR_COV_FLOOR * np.eye(2))

    def differs(self, ab):
        """True = pixel khac mau bang tai."""
        da = ab[..., 0] - np.float32(self.mean[0])
        db = ab[..., 1] - np.float32(self.mean[1])
        i = self.inv.astype(np.float32)
        m2 = da * da * i[0, 0] + 2 * da * db * i[0, 1] + db * db * i[1, 1]
        e2 = da * da + db * db
        return (m2 > COLOR_SIGMA ** 2) & (e2 > COLOR_MIN_DAB ** 2)


class ObjectIsolator:
    """Chay trong luong camera: process() moi frame. Cac ham con lai an toan goi tu luong khac."""

    def __init__(self, shape, plane_file, source):
        self.shape = tuple(shape)            # (h, w) anh mau
        self.plane_file = Path(plane_file)
        self.source = source
        self.sl = mh.roi_slices(self.shape)
        self.y0, self.x0 = self.sl[0].start, self.sl[1].start
        self.roi_h = self.sl[0].stop - self.sl[0].start
        self.roi_w = self.sl[1].stop - self.sl[1].start

        self._lock = threading.Lock()
        self._calib = None                   # list frame dang gom, None = khong hieu chinh
        self._calib_requested = False
        self._last_error = ""
        self._det = None
        self._plane = None
        self._tracker = mh.Tracker()
        self._passed = deque(maxlen=PASSED_KEEP)
        self._status = {}
        self._frames = 0
        self._fps = 0.0
        self._t_last = None
        self._proc_ms = 0.0
        self._belt = BeltColorModel()
        self.marker_reader = None            # aruco_debug.MarkerReader: marker = vat (--aruco), bo qua vat thuong
        self._n_color = 0                    # so vat frame nay dung hinh chu nhat theo mau
        self._n_top = 0                      # ... trong do da bo duoc mat ben
        h, w = self.shape                    # pinhole (fx, fy, ppx, ppy); set_intrinsics() thay bang so that
        f = (w / 2) / np.tan(np.radians(mh.HFOV_DEG / 2))
        self._pinhole = (f, f, w / 2, h / 2)

        if self.plane_file.exists():
            try:
                self._set_plane(mh.load_plane(self.shape, self.plane_file))
                print(f"[ISO] Dung mat phang {self.plane_file.name} ({self._plane['time']}, "
                      f"cach {self._plane['distance_mm']:.0f} mm, nghieng {self._plane['tilt_deg']:.2f} deg)")
            except SystemExit as exc:          # load_plane bao loi bang SystemExit
                self._last_error = str(exc)
                print(f"[ISO] {exc}")
        else:
            print(f"[ISO] Chua co {self.plane_file.name}: de bang tai TRONG roi bam 'Hieu chinh' tren GUI.")

    # ------------------------------------------------------------------ luong HTTP
    def request_calibration(self):
        """Yeu cau hieu chinh lai mat phang bang tai (bang tai phai TRONG). Tra ve (ok, thong bao)."""
        with self._lock:
            if self._calib is not None or self._calib_requested:
                return False, "Dang hieu chinh."
            self._calib_requested = True
        print(f"[ISO] Hieu chinh: gom {CALIB_FRAMES} frame, giu bang tai trong...")
        return True, f"Bat dau hieu chinh ({CALIB_FRAMES} frame)."

    def status(self):
        with self._lock:
            return dict(self._status)

    # ------------------------------------------------------------------ luong camera
    def set_intrinsics(self, intr):
        """intr: rs.intrinsics hoac dict {fx, fy, ppx, ppy} cua anh mau."""
        get = intr.get if isinstance(intr, dict) else lambda k: getattr(intr, k)
        self._pinhole = tuple(float(get(k)) for k in ("fx", "fy", "ppx", "ppy"))

    def _top_face(self, sil, hgt, ok, x0, y0):
        """Mat tren cua vat tu vien mau `sil` (mask cua so nho, goc o pixel (x0, y0) ca frame).
        hgt / ok: chieu cao (mm) va pixel depth hop le cung cua so. None = khong tin duoc."""
        hs = hgt[sil & ok]
        if len(hs) < 20:
            return None
        peak = float(np.percentile(hs, 95))
        level = float(np.median(hs[hs >= TOP_LEVEL_FRAC * peak]))
        a, b, c = self._plane["coef"]
        fx, fy, ppx, ppy = self._pinhole
        n = np.array([a * fx, b * fy, a * ppx + b * ppy + c])      # phap tuyen mat bang tai (he camera)
        un, vn = ppx + fx * n[0] / n[2], ppy + fy * n[1] / n[2]    # nadir: noi khong nhin thay mat ben nao
        ys, xs = np.nonzero(sil)
        z = 1.0 / (a * (xs.mean() + x0) + b * (ys.mean() + y0) + c)
        if not 0.0 < level < 0.5 * z:
            return None
        s = z / (z - level)
        M = np.float32([[s, 0, (un - x0) * (1 - s)], [0, s, (vn - y0) * (1 - s)]])
        grown = cv2.warpAffine(sil.astype(np.float32), M, (sil.shape[1], sil.shape[0]), flags=cv2.INTER_LINEAR)
        top = sil & (grown >= 0.5)
        core = sil & ok & (hgt > level - TOP_CORE_TOL_MM)
        if not top.any() or (top & core).sum() < TOP_MIN_CORE * core.sum():
            return None
        return top

    def tracks(self):
        """Tat ca vat dang theo doi (ke ca vua mat dau)."""
        return list(self._tracker.tracks)

    def plane_model(self):
        """(he so 1/Z = a*u + b*v + c, khoang cach d mm, do troi mm) hoac None neu chua hieu chinh."""
        if self._det is None:
            return None
        return tuple(self._plane["coef"]), self._det.d, float(self._det.offset)

    def _set_plane(self, plane):
        self._plane = plane
        self._det = mh.Detector(plane, self.shape)
        self._tracker = mh.Tracker()          # mat phang moi -> theo doi lai tu dau (giong live_max_height)

    def process(self, z_roi_mm, color=None):
        """z_roi_mm: depth (mm, float32) CHI vung ROI, NaN = khong hop le.
        color: anh mau BGR CA frame (depth da align theo mau) de lam gon hinh chu nhat; None = chi depth.
        Tra ve ket qua mh.Detector.process() (them "tracks": vat dang hien thi) hoac None."""
        t0 = time.perf_counter()
        self._frames += 1
        with self._lock:
            if self._calib_requested:
                self._calib_requested = False
                self._calib = []
                self._last_error = ""
            calib = self._calib

        result = None
        if calib is not None:
            calib.append(z_roi_mm)
            if len(calib) >= CALIB_FRAMES:
                try:
                    plane = mh.fit_and_save_plane(calib, self.shape, self.source,
                                                  [self._frames - len(calib) + 1, self._frames],
                                                  self.plane_file)
                    self._set_plane(plane)
                except RuntimeError as exc:
                    self._last_error = f"Hieu chinh that bai: {exc}"
                    print(f"[ISO] {self._last_error}")
                with self._lock:
                    self._calib = None
        elif self._det is not None:
            result = self._det.process(z_roi_mm)
            if self.marker_reader is not None:
                result.update(d=self._det.d, inv_fit=self._det.inv_fit)
                result["objects"] = self.marker_reader.objects(color, result, self.sl)
            else:
                self._refine_color(result, None if color is None else color[self.sl])
            for summ in self._tracker.update(result["objects"], self._frames):
                print(f"[ISO] {mh.format_summary(summ)}")
                self._passed.appendleft(summ)
            result["tracks"] = self._tracker.visible()

        self._update_stats(t0, result)
        return result

    def _refine_color(self, result, color_roi):
        """Thay o["rect"] (va o["px"]) cua tung vat bang hinh chu nhat cua mask mau neu tin duoc.
        Giu ban depth o o["rect_depth"] / o["px_depth"]; o["mask_src"] = "top" (chi mat tren) | "color" | "depth"."""
        self._n_color = self._n_top = 0
        result["color_obj"] = result["top_obj"] = None
        for o in result["objects"]:
            o["mask_src"] = "depth"
        if not COLOR_REFINE or color_roi is None:
            return
        lab = cv2.cvtColor(color_roi, cv2.COLOR_BGR2Lab)
        L = lab[..., 0]
        ab = lab[..., 1:].astype(np.float32) - 128.0
        height, valid, obj = result["height"], result["valid"], result["obj"]
        rh, rw = obj.shape
        color_obj = np.zeros((rh, rw), bool)
        result["color_obj"] = color_obj
        top_obj = result["top_obj"] = np.zeros((rh, rw), bool)

        if self._belt.ready and result["objects"]:
            n, labels, stats, _ = cv2.connectedComponentsWithStats(obj.astype(np.uint8), connectivity=8)
            tall = valid & (height > mh.HEIGHT_THRESH_MM)
            m = COLOR_MARGIN_PX
            k_win = np.ones((2 * m + 1, 2 * m + 1), np.uint8)
            k3 = np.ones((3, 3), np.uint8)
            for o in result["objects"]:
                k = labels[o["y"] - self.y0, o["x"] - self.x0]   # mask depth chua dinh cao cua vat
                if k == 0:
                    continue
                bx, by, bw, bh = stats[k, :4]
                x1, y1 = max(bx - m, 0), max(by - m, 0)
                x2, y2 = min(bx + bw + m, rw), min(by + bh + m, rh)
                comp = labels[y1:y2, x1:x2] == k
                core = comp & tall[y1:y2, x1:x2]                   # phan chac chan la vat (cao hon bang tai)
                if not core.any():
                    continue
                win = cv2.dilate(comp.astype(np.uint8), k_win) > 0
                ab_c = ab[y1:y2, x1:x2]
                cm = self._belt.differs(ab_c) & win
                chroma = np.hypot(ab_c[..., 0], ab_c[..., 1])
                if np.median(chroma[core]) > 2 * GLARE_CHROMA:     # vat co mau -> bo loe sang trang tren bang tai
                    cm &= ~((L[y1:y2, x1:x2] > GLARE_L) & (chroma < GLARE_CHROMA))
                cm = cv2.morphologyEx(cm.astype(np.uint8), cv2.MORPH_OPEN, k3)
                cm = cv2.morphologyEx(cm, cv2.MORPH_CLOSE, k3)
                nc, cl = cv2.connectedComponents(cm, connectivity=8)
                hit = np.unique(cl[core & (cl > 0)])
                if nc <= 1 or len(hit) == 0:
                    continue
                ref = _fill_holes(np.isin(cl, hit))                # chi giu manh mau cham phan cao cua vat
                area = int(ref.sum())
                if area < COLOR_MIN_FRAC * core.sum() or area > COLOR_MAX_GROW * comp.sum():
                    continue                                       # mau khong tin duoc -> giu depth
                face, src = ref, "color"
                if TOP_FACE:
                    top = self._top_face(ref, height[y1:y2, x1:x2], valid[y1:y2, x1:x2], x1 + self.x0, y1 + self.y0)
                    if top is not None:
                        face, src = top, "top"
                        top_obj[y1:y2, x1:x2] |= top
                        self._n_top += 1
                ys, xs = np.nonzero(face)
                pts = np.column_stack([xs + x1 + self.x0, ys + y1 + self.y0]).astype(np.float32)
                o["rect_depth"], o["px_depth"] = o["rect"], o["px"]
                o["rect"], o["px"], o["mask_src"] = cv2.minAreaRect(pts), len(pts), src
                color_obj[y1:y2, x1:x2] |= ref
                self._n_color += 1

        # Hoc mau bang tai tu pixel depth bao la mat bang tai (giong cach Detector bam do troi)
        surf = valid & ~obj & (np.abs(height) < 3 * mh.INLIER_MM)
        self._belt.update(ab, surf)

    @staticmethod
    def _track_info(t):
        o = t.obj                                  # do do cua frame gan nhat
        length, width, ang = _long_side(t.w, t.h, t.a)
        return {
            "id": t.id,
            "u": round(float(t.cx), 1), "v": round(float(t.cy), 1),        # tam da loc (pixel)
            "angle_deg": round(float(ang), 1),
            "len_px": round(float(length), 1), "wid_px": round(float(width), 1),
            "area_px": o["px"],
            "h_mm": round(t.height_now(), 1),                                # trung vi N frame gan nhat
            "h_raw_mm": round(o["h"], 1),                                    # frame nay
            "h_p99_mm": round(o["hp"], 1),
            "peak_u": o["x"], "peak_v": o["y"],                              # diem cao nhat (pixel)
            "z_mm": round(o["z"], 1),                                        # depth tai dinh
            "edge": o["border"],                                             # cham bien ROI
            "mask": o.get("mask_src", "depth"),                              # hinh chu nhat theo mat tren / mau / depth
            "vx_px": round(float(t.vx), 2), "vy_px": round(float(t.vy), 2),  # pixel / frame
            "frames": len(t.heights),
        }

    @staticmethod
    def _passed_info(s):
        return {"id": s["id"], "h_mm": round(s["h"], 1), "p10_mm": round(s["p10"], 1),
                "p90_mm": round(s["p90"], 1), "n": s["n"], "partial": s["partial"],
                "first": s["frames"][0], "last": s["frames"][1]}

    def _update_stats(self, t0, result):
        now = time.perf_counter()
        dt = (now - self._t_last) if self._t_last else 0.0
        self._t_last = now
        if dt > 0:
            self._fps = 0.9 * self._fps + 0.1 / dt if self._fps else 1.0 / dt
        self._proc_ms = 0.95 * self._proc_ms + 0.05 * 1000 * (now - t0) if self._frames > 1 else 1000 * (now - t0)

        plane = self._plane
        drift = float(self._det.offset) if self._det is not None else 0.0
        tracks = [self._track_info(t) for t in (result["tracks"] if result else [])]
        bv = self._tracker.belt_v
        with self._lock:
            calib = self._calib
            self._status = {
                "source": self.source,
                "frame": self._frames,
                "fps": round(self._fps, 1),
                "proc_ms": round(self._proc_ms, 1),
                "roi": list(mh.ROI) if mh.ROI is not None else None,
                "calibrated": plane is not None,
                "calibrating": None if calib is None else {"done": len(calib), "total": CALIB_FRAMES},
                "plane": None if plane is None else {
                    "file": self.plane_file.name, "time": plane["time"],
                    "distance_mm": round(plane["distance_mm"], 1), "tilt_deg": round(plane["tilt_deg"], 2),
                    "rms_mm": round(plane["rms_mm"], 2)},
                "drift_mm": round(drift, 2),
                "drift_warn": abs(drift) > mh.RECAL_WARN_MM,
                "color": {"enabled": COLOR_REFINE, "ready": self._belt.ready,
                          "belt_ab": None if self._belt.mean is None else
                          [round(float(self._belt.mean[0]), 1), round(float(self._belt.mean[1]), 1)],
                          "refined": self._n_color,                          # so vat frame nay lam gon theo mau
                          "top": self._n_top},                               # ... va da bo mat ben
                "belt_v_px": [round(float(bv[0]), 2), round(float(bv[1]), 2)],   # hoc tu cac vat (pixel/frame)
                "error": self._last_error,
                "t": time.time(),
                "objects": tracks,                                            # vat dang trong ROI
                "passed": [self._passed_info(s) for s in self._passed],       # vat vua di qua, moi nhat truoc
            }

    # ------------------------------------------------------------------ hien thi
    def draw(self, color, result):
        """Ve ROI, hinh chu nhat da lam muot + id + chieu cao (mh.draw_tracks) len ban sao anh mau."""
        out = color.copy()
        st = self.status()
        if mh.ROI is not None:
            cv2.rectangle(out, tuple(mh.ROI[:2]), tuple(mh.ROI[2:]), (0, 255, 0), 1)
            cv2.line(out, (mh.TRIGGER_LINE, mh.ROI[1]),(mh.TRIGGER_LINE, mh.ROI[3]),(0,255,0), 1, cv2.LINE_AA)
        if result is not None:
            if result.get("color_obj") is not None:              # vien mask mau frame nay (vang)
                cnts, _ = cv2.findContours(result["color_obj"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(out, [c + np.array([self.x0, self.y0]) for c in cnts], -1, (0, 255, 255), 1)
                cnts, _ = cv2.findContours(result["top_obj"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)           # mat tren (hong)
                cv2.drawContours(out, [c + np.array([self.x0, self.y0]) for c in cnts], -1, (255, 0, 255), 1)
            mh.draw_tracks(out, result["tracks"])
            for t in result["tracks"]:                           # dau x = tam vat (tam da loc, robot_link dung)
                c = (int(round(t.cx)), int(round(t.cy)))
                cv2.drawMarker(out, c, (0, 0, 0), cv2.MARKER_TILTED_CROSS, 9, 3)
                cv2.drawMarker(out, c, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 9, 1)
        if self.marker_reader is not None:                       # nhac dang o che do marker
            seen = ", ".join(f"#{t.id}=M{t.obj['marker']}" for t in (result["tracks"] if result else []))
            for col_, th in (((0, 0, 0), 3), ((255, 200, 0), 1)):
                cv2.putText(out, f"CHE DO ARUCO: chi nhan marker {seen}", (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col_, th)
        if st.get("calibrating"):
            c = st["calibrating"]
            text, col = f"HIEU CHINH {c['done']}/{c['total']} - giu bang tai trong", (0, 255, 255)
        elif not st.get("calibrated"):
            text, col = "CHUA HIEU CHINH - bang tai trong roi bam Hieu chinh", (0, 0, 255)
        else:
            text = f"{st['fps']:4.1f} fps | xu ly {st['proc_ms']:4.1f} ms | troi {st['drift_mm']:+.1f} mm"
            col = (0, 0, 255) if st["drift_warn"] else (0, 255, 255)
        cv2.putText(out, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
        cv2.putText(out, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1)
        return out

    def height_view(self, result):
        """Ban do chieu cao vung ROI (0..HEIGHT_VIS_MAX_MM, TURBO) + vien vat tho (trang)
        + hinh chu nhat da lam muot, phong to de xem."""
        s = HEIGHT_VIS_SCALE
        if result is None:
            out = np.zeros((self.roi_h * s, self.roi_w * s, 3), np.uint8)
            cv2.putText(out, "chua hieu chinh" if self._plane is None else "dang hieu chinh",
                        (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
            return out
        out = mh.height_to_colormap(result["height"], result["valid"])
        out = cv2.resize(out, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
        cnts, _ = cv2.findContours(result["obj"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, [c * s + s // 2 for c in cnts], -1, (255, 255, 255), 1)   # mask depth frame nay
        if result.get("color_obj") is not None:                                         # mask mau frame nay
            cnts, _ = cv2.findContours(result["color_obj"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(out, [c * s + s // 2 for c in cnts], -1, (0, 255, 255), 1)
        off = np.array([self.x0, self.y0], np.float32)
        for t in result["tracks"]:
            box = ((t.box() - off) * s).astype(np.int32)
            col = (0, 165, 255) if t.obj["border"] else (0, 0, 255)          # cam = cham bien ROI
            cv2.polylines(out, [box], True, col, 2)
            c = (int(round((t.cx - self.x0) * s + s // 2)), int(round((t.cy - self.y0) * s + s // 2)))
            cv2.drawMarker(out, c, (0, 0, 0), cv2.MARKER_TILTED_CROSS, 12, 3)   # dau x = tam vat
            cv2.drawMarker(out, c, col, cv2.MARKER_TILTED_CROSS, 12, 1)
            label = f"#{t.id} {t.height_now():.1f}mm"
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            org = (max(2, min(int(box[:, 0].min()), out.shape[1] - tw - 2)), max(th + 2, int(box[:, 1].min()) - 6))
            cv2.putText(out, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(out, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        return out
