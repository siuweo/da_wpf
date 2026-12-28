"""Tach vat tren bang tai tu depth D455 (da align theo anh mau 640x480): mat phang bang tai, ban do chieu cao,
tung vat (Detector) va theo doi vat qua cac frame (Tracker). Khong RANSAC, khong anh nen.

Mat phang bang tai do 1 LAN (hieu chinh, bang tai TRONG) roi luu vao plane_live.json. Moi frame:
  1. Chieu cao = khoang cach vuong goc den mat phang co dinh (tu bu do nghieng camera).
  2. Vat = pixel cao hon mat phang > HEIGHT_THRESH_MM, gop manh, lap lo.
     Canh depth (buoc nhay lon) giup khep vien vat; pixel tren canh bi loai khi lay max.
  3. Chieu cao lon nhat lay tren ban do da loc trung vi (1 pixel nhieu khong day max len).
Chi xu ly vung ROI. Toa do o day la PIXEL anh mau + chieu cao (mm) so voi bang tai.
Dung boi object_isolation.py (lam gon theo mau, ve, trang thai).
"""

import json
import time
from pathlib import Path

import cv2
import numpy as np

# ====================== CAU HINH ======================
ROI = (135, 250, 506, 410)  # Vung xet (x1, y1, x2, y2), pixel anh mau 640x480, tinh ca bien. None = ca frame
HFOV_DEG = 90.0            # FOV ngang camera RGB D455 (depth da align theo RGB), xap xi - chi dung cho do nghieng
TRIGGER_LINE = 450         # vach doc ve len anh RGB (chi de nhin)

# Hieu chinh mat phang
INLIER_MM = 2.0            # Diem cach mat phang < bay nhieu mm -> thuoc be mat
RECAL_WARN_MM = 3.0        # Be mat lech khoi mat phang da luu > muc nay -> canh bao hieu chinh lai
DRIFT_ALPHA = 0.05         # Toc do bam theo do troi cham cua be mat (0 = tat). Bu nhiet camera, rung bang tai

# Vat
HEIGHT_THRESH_MM = 2.5     # Pixel cao hon mat phang > muc nay -> thuoc vat (de ve mask)
MIN_PEAK_MM = 8.0          # Chi bao co vat neu dinh cao >= muc nay (bo go/nhan tren bang tai)
EDGE_STEP_MM = 4.0         # Buoc nhay depth giua 2 pixel lien ke > muc nay -> canh
MIN_BLOB_AREA = 80         # Bo vat (sau khi gop manh) nho hon (pixel)
SPECK_NEIGHBORS = 3        # Pixel cao phai co >= bay nhieu pixel cao trong o 3x3 (bo dom le, giu vanh mong)
SHADOW_LINK = 2            # Lo depth (bong stereo) cach vung cao <= bay nhieu pixel -> tinh la vien vat
GROUP_KERNEL = 9           # Gop cac manh gan nhau thanh 1 vat (vd. vanh coc mong bi dut)
SMOOTH_KERNEL = 5          # Loc trung vi truoc khi lay max (3 hoac 5)
TOP_PERCENTILE = 99        # In them chieu cao o phan vi nay
APPROX_EPS = 0.02          # Lam gon vien vat (ti le chu vi). 0 = giu nguyen vien

# Theo doi vat qua cac frame (lam muot hinh dang + chieu cao, 1 ket qua / vat)
TRACK_MAX_DIST = 30        # Vat moi cach vi tri du doan <= bay nhieu pixel -> cung 1 vat
TRACK_MAX_MISSES = 5       # Mat dau bay nhieu frame lien tiep -> vat da di qua
TRACK_MIN_FRAMES = 3       # Vat xuat hien it hon -> bo qua (nhieu, tay luot qua)
POS_ALPHA, POS_BETA = 0.4, 0.1  # Loc alpha-beta cho tam vat (bam theo bang tai, it tre)
SHAPE_ALPHA = 0.2          # Lam muot kich thuoc / goc cua hinh chu nhat
HEIGHT_WINDOW = 9          # Chieu cao hien thi = trung vi N frame gan nhat

# Hien thi
HEIGHT_VIS_MAX_MM = 30.0   # Thang mau ban do chieu cao 0..muc nay
# ======================================================


def roi_slices(shape):
    """ROI -> (slice_y, slice_x), da cat theo kich thuoc frame."""
    h, w = shape
    if ROI is None:
        return slice(0, h), slice(0, w)
    x1, y1, x2, y2 = ROI
    return slice(max(y1, 0), min(y2 + 1, h)), slice(max(x1, 0), min(x2 + 1, w))


# ---------------- Mat phang (hinh hoc) ----------------
def plane_geometry(coef, shape):
    """Mat phang 1/Z = a*u + b*v + c (u, v pixel ca frame) -> (d_mm, phap tuyen don vi n)."""
    h, w = shape
    f = (w / 2) / np.tan(np.radians(HFOV_DEG / 2))
    a, b, c = coef
    nd = np.array([a * f, b * f, c + a * w / 2 + b * h / 2])  # = n / d
    d = 1.0 / np.linalg.norm(nd)
    return d, nd * d


def robust_plane(u, v, z):
    """Binh phuong toi thieu, lap lai bo diem ngoai lai (vat, lo, nhieu). Khong RANSAC."""
    M = np.column_stack([u, v, np.ones_like(u)])
    inv = 1.0 / z
    keep = np.ones(len(z), dtype=bool)
    for _ in range(8):
        coef, *_ = np.linalg.lstsq(M[keep], inv[keep], rcond=None)
        res = 1.0 / (M @ coef) - z  # mm, >0: gan camera hon (cao hon mat phang)
        mad = 1.4826 * np.median(np.abs(res[keep]))
        new_keep = np.abs(res) < max(3 * mad, INLIER_MM)
        if np.array_equal(new_keep, keep):
            break
        keep = new_keep
    return coef, res, keep


def fit_and_save_plane(crops_mm, shape, source, frames, plane_file):
    """Fit mat phang tu cac frame bang tai trong (vung ROI, mm, NaN = khong hop le) va luu file.

    Dung chung cho hieu chinh tu video va tu camera truc tiep. Tra ve dict da luu.
    """
    sl = roi_slices(shape)
    y0, x0 = sl[0].start, sl[1].start
    us, vs, zs = [], [], []
    for z in crops_mm:
        yy, xx = np.nonzero(~np.isnan(z))
        pick = slice(None, None, 4)  # Lay 1/4 diem moi frame la du
        us.append(xx[pick] + x0)
        vs.append(yy[pick] + y0)
        zs.append(z[yy[pick], xx[pick]])
    u, v, z = (np.concatenate(a).astype(np.float64) for a in (us, vs, zs))
    if len(z) < 500:
        raise RuntimeError("Qua it diem depth hop le trong ROI de hieu chinh.")
    coef, res, keep = robust_plane(u, v, z)

    d, nrm = plane_geometry(coef, shape)
    tilt = float(np.degrees(np.arccos(abs(nrm[2]))))
    zfit = 1.0 / (coef[0] * u + coef[1] * v + coef[2])
    rms = float(np.sqrt(np.mean(res[keep] ** 2)))
    data = {"coef": [float(c) for c in coef], "shape": list(shape), "roi": ROI,
            "tilt_deg": tilt, "distance_mm": float(d), "rms_mm": rms,
            "source": str(source), "frames": frames,
            "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    Path(plane_file).write_text(json.dumps(data, indent=2))

    print(f"Hieu chinh tu {len(crops_mm)} frame ({source})")
    print(f"  Diem dung de fit: {keep.sum()} / {len(z)} ({100 * keep.mean():.0f}%)")
    print(f"  Khoang cach camera -> bang tai: {d:.1f} mm | nghieng {tilt:.2f} deg")
    print(f"  Z cua bang tai trong ROI: {zfit.min():.1f} - {zfit.max():.1f} mm "
          f"(chenh {np.ptp(zfit):.1f} mm do nghieng -> 1 nguong Z co dinh se sai chung nay)")
    print(f"  Do gho ghe be mat (RMS): {rms:.2f} mm")
    if keep.mean() < 0.8:
        print("  CANH BAO: >20% diem bi loai - co the co vat/tay trong cac frame hieu chinh.")
    print(f"Da luu {plane_file}")
    return data


def load_plane(shape, plane_file):
    plane_file = Path(plane_file)
    if not plane_file.exists():
        raise SystemExit(f"Chua co {plane_file}. De bang tai TRONG roi bam 'Hieu chinh bang tai' tren GUI.")
    data = json.loads(plane_file.read_text())
    if tuple(data["shape"]) != tuple(shape):
        raise SystemExit(f"{plane_file} hieu chinh cho frame {data['shape']}, nguon hien tai {list(shape)}."
                         " Hieu chinh lai.")
    if data.get("roi") is not None and ROI is not None and tuple(data["roi"]) != tuple(ROI):
        print(f"Canh bao: ROI da doi tu luc hieu chinh {data['roi']} -> nen hieu chinh lai.")
    return data


# ---------------- Xu ly 1 frame ----------------
def fill_holes(mask):
    """Lap kin ben trong moi vien ngoai."""
    m = mask.astype(np.uint8) * 255
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = np.zeros_like(m)
    if APPROX_EPS > 0:
        contours = [cv2.approxPolyDP(c, APPROX_EPS * cv2.arcLength(c, True), True) for c in contours]
    if contours:
        cv2.drawContours(out, contours, -1, 255, thickness=cv2.FILLED)
    return out > 0


class Detector:
    """Do chieu cao trong ROI voi mat phang co dinh. Dung duoc cho video hoac camera truc tiep."""

    def __init__(self, plane, shape):
        self.sl = roi_slices(shape)
        self.y0, self.x0 = self.sl[0].start, self.sl[1].start
        coef = plane["coef"]
        d, _ = plane_geometry(coef, shape)
        self.d = float(d)  # float Python -> phep nhan giu float32
        self.tilt = plane["tilt_deg"]
        vv, uu = np.mgrid[self.sl].astype(np.float32)
        self.inv_fit = (coef[0] * uu + coef[1] * vv + coef[2]).astype(np.float32)  # 1/Z mat phang
        self.k_link = np.ones((2 * SHADOW_LINK + 1, 2 * SHADOW_LINK + 1), np.uint8)
        self.k_group = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (GROUP_KERNEL, GROUP_KERNEL))
        self.offset = 0.0  # Do troi hien tai cua be mat so voi mat phang da luu (mm)

    def process(self, z):
        """z: depth (mm, float32) CHI vung ROI, NaN = khong hop le. Tra ve dict ket qua."""
        valid = ~np.isnan(z)
        z0 = np.where(valid, z, 0).astype(np.float32)
        height = (self.d * (1.0 - z0 * self.inv_fit)).astype(np.float32, copy=False)  # mm, >0 = phia camera
        height -= np.float32(self.offset)  # Bu do troi (uoc luong tu cac frame truoc)
        height[~valid] = 0

        # Canh depth
        zb = cv2.medianBlur(z0, 5)
        gx = cv2.Sobel(zb, cv2.CV_32F, 1, 0, ksize=3) / 8.0
        gy = cv2.Sobel(zb, cv2.CV_32F, 0, 1, ksize=3) / 8.0
        near_invalid = cv2.dilate((~valid).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        edges = (cv2.magnitude(gx, gy) > EDGE_STEP_MM) & ~near_invalid

        # Vat: nguong chieu cao -> bo dom le (giu vanh mong) -> noi bong stereo + canh lan can
        #      -> gop manh -> lap lo
        tall = (valid & (height > HEIGHT_THRESH_MM)).astype(np.uint8)
        count = cv2.boxFilter(tall, cv2.CV_16U, (3, 3), normalize=False)
        tall = tall & (count >= SPECK_NEIGHBORS).astype(np.uint8)
        near = cv2.dilate(tall, self.k_link) > 0
        # Vien vat thuong la vong lo depth (bong stereo) hoac canh depth -> dung de khep vien
        shape = (tall > 0) | (near & (~valid | edges))
        shape = cv2.morphologyEx(shape.astype(np.uint8), cv2.MORPH_CLOSE, self.k_group) > 0
        shape = fill_holes(shape)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(shape.astype(np.uint8), connectivity=8)
        tall_count = np.bincount(labels.ravel(), weights=tall.ravel(), minlength=n)
        keep = np.zeros(n, dtype=bool)
        keep[1:] = (stats[1:, cv2.CC_STAT_AREA] >= MIN_BLOB_AREA) & (tall_count[1:] >= MIN_BLOB_AREA // 4)
        obj = keep[labels]  # Hinh vat day du (gom ca bong); do chieu cao chi dung pixel hop le

        # Do troi: be mat (khong phai vat) nam cach mat phang bao nhieu -> cap nhat cham
        surf = valid & ~obj & (np.abs(height) < 3 * INLIER_MM)
        surf_vals = height[surf][::4]
        if len(surf_vals) > 500:
            self.offset += DRIFT_ALPHA * float(np.median(surf_vals))
        result = {"height": height, "valid": valid, "edges": edges, "obj": obj,
                  "objects": [], "best": None, "surf_offset": self.offset}
        ids = np.nonzero(keep)[0]
        if len(ids) == 0:
            return result

        # Tung vat: dinh cao (ban do loc trung vi, bo pixel tren canh), hinh chu nhat xoay
        edge_band = cv2.dilate(edges.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        smooth = cv2.medianBlur(height, SMOOTH_KERNEL)
        rh, rw = obj.shape
        for k in ids:
            x, y, w, h = stats[k, :4]
            comp = labels[y:y + h, x:x + w] == k
            v = valid[y:y + h, x:x + w]
            pick = comp & v & ~edge_band[y:y + h, x:x + w]
            if not pick.any():
                pick = comp & v
            if not pick.any():
                continue
            ys, xs = np.nonzero(pick)
            hs = smooth[y:y + h, x:x + w][ys, xs]
            j = int(hs.argmax())
            if hs[j] < MIN_PEAK_MM:
                continue  # Chi la go / nhieu tren be mat
            cy, cx = np.nonzero(comp)
            pts = np.column_stack([cx + x + self.x0, cy + y + self.y0]).astype(np.float32)
            result["objects"].append({
                "h": float(hs[j]), "x": int(xs[j] + x) + self.x0, "y": int(ys[j] + y) + self.y0,
                "z": float(z0[y + ys[j], x + xs[j]]),
                "hp": float(np.percentile(height[y:y + h, x:x + w][ys, xs], TOP_PERCENTILE)),
                "px": int(comp.sum()),
                "rect": cv2.minAreaRect(pts),  # ((cx, cy), (w, h), goc) toa do ca frame
                "border": bool(x == 0 or y == 0 or x + w >= rw or y + h >= rh),  # cham bien ROI
            })
        result["objects"].sort(key=lambda o: -o["h"])
        if result["objects"]:
            result["best"] = result["objects"][0]
        return result


# ---------------- Theo doi vat qua cac frame ----------------
class Track:
    """1 vat dang di qua ROI: tam (loc alpha-beta), kich thuoc/goc (EMA), lich su chieu cao."""

    def __init__(self, tid, obj, frame, v0=(0.0, 0.0)):
        (cx, cy), (w, h), a = obj["rect"]
        self.id, self.first, self.last = tid, frame, frame
        self.cx, self.cy = cx, cy
        self.vx, self.vy = v0  # Bat dau voi van toc bang tai da biet
        self.w, self.h, self.a = w, h, a
        self.misses = 0
        self.heights = []   # (chieu cao, cham bien ROI?)
        self.obj = obj      # Do do cua frame gan nhat
        self._add(obj)

    def _add(self, obj):
        self.heights.append((obj["h"], obj["border"]))
        self.obj = obj

    def predict(self):
        return self.cx + self.vx, self.cy + self.vy

    def update(self, obj, frame):
        (rx, ry), (w, h), a = obj["rect"]
        px, py = self.predict()
        ex, ey = rx - px, ry - py
        self.cx, self.cy = px + POS_ALPHA * ex, py + POS_ALPHA * ey
        self.vx += POS_BETA * ex
        self.vy += POS_BETA * ey
        # Hinh chu nhat (w, h, a) == (h, w, a + 90): chon cach doc gan goc hien tai nhat
        d = a - self.a
        k = round(d / 90.0)
        d -= 90.0 * k
        if k % 2:
            w, h = h, w
        self.a += SHAPE_ALPHA * d
        self.w += SHAPE_ALPHA * (w - self.w)
        self.h += SHAPE_ALPHA * (h - self.h)
        self.misses = 0
        self.last = frame
        self._add(obj)

    def coast(self):
        """Khong thay vat frame nay: di tiep theo van toc du doan."""
        self.cx, self.cy = self.predict()
        self.misses += 1

    def height_now(self):
        """Chieu cao hien thi: trung vi N frame gan nhat (uu tien frame khong cham bien ROI)."""
        recent = self.heights[-HEIGHT_WINDOW:]
        inside = [h for h, b in recent if not b]
        return float(np.median(inside or [h for h, _ in recent]))

    def summary(self):
        """Ket qua cuoi cho vat: chi dung frame vat nam tron trong ROI neu co du."""
        inside = [h for h, b in self.heights if not b]
        hs = np.array(inside if len(inside) >= TRACK_MIN_FRAMES else [h for h, _ in self.heights])
        return {"id": self.id, "h": float(np.median(hs)), "p10": float(np.percentile(hs, 10)),
                "p90": float(np.percentile(hs, 90)), "n": len(hs), "partial": len(inside) < TRACK_MIN_FRAMES,
                "frames": (self.first, self.last)}

    def box(self):
        return cv2.boxPoints(((self.cx, self.cy), (self.w, self.h), self.a)).astype(np.int32)


class Tracker:
    def __init__(self):
        self.tracks, self.next_id = [], 1
        self.belt_v = np.zeros(2)  # Van toc bang tai (pixel/frame), hoc tu cac vat da theo doi

    def update(self, objects, frame):
        """Ghep vat cua frame nay voi cac vat dang theo doi. Tra ve danh sach vat vua di qua (da xong)."""
        pairs = []
        for ti, t in enumerate(self.tracks):
            px, py = t.predict()
            for oi, o in enumerate(objects):
                d = np.hypot(o["rect"][0][0] - px, o["rect"][0][1] - py)
                if d <= TRACK_MAX_DIST:
                    pairs.append((d, ti, oi))
        used_t, used_o = set(), set()
        for d, ti, oi in sorted(pairs):
            if ti in used_t or oi in used_o:
                continue
            self.tracks[ti].update(objects[oi], frame)
            used_t.add(ti)
            used_o.add(oi)
        for ti, t in enumerate(self.tracks):
            if ti not in used_t:
                t.coast()
            elif len(t.heights) >= 5:
                self.belt_v += 0.05 * (np.array([t.vx, t.vy]) - self.belt_v)
        for oi, o in enumerate(objects):
            if oi in used_o:
                continue
            # Manh vo cua 1 vat dang theo doi (vat bi tach lam 2 vai frame) -> khong tao vat moi
            cx, cy = o["rect"][0]
            if any(np.hypot(cx - t.cx, cy - t.cy) <= TRACK_MAX_DIST for t in self.tracks):
                continue
            self.tracks.append(Track(self.next_id, o, frame, tuple(self.belt_v)))
            self.next_id += 1
        done = [t for t in self.tracks if t.misses > TRACK_MAX_MISSES]
        self.tracks = [t for t in self.tracks if t.misses <= TRACK_MAX_MISSES]
        return [t.summary() for t in done if len(t.heights) >= TRACK_MIN_FRAMES]

    def visible(self):
        """Vat dang hien thi (da xuat hien du so frame, chua mat dau)."""
        return [t for t in self.tracks if len(t.heights) >= TRACK_MIN_FRAMES and t.misses == 0]


def format_summary(s):
    note = " (chi thay 1 phan, cham bien ROI)" if s["partial"] else ""
    return (f"=> VAT #{s['id']}: cao {s['h']:.1f} mm  (p10-p90 {s['p10']:.1f}-{s['p90']:.1f},"
            f" {s['n']} frame, frame {s['frames'][0]}-{s['frames'][1]}){note}")


def draw_tracks(img, tracks, offset=(0, 0)):
    """Ve hinh chu nhat da lam muot + id + chieu cao. offset: tru di neu img la anh ROI."""
    ox, oy = offset
    for t in tracks:
        box = t.box() - np.array([ox, oy], np.int32)
        cv2.polylines(img, [box], True, (0, 0, 255), 2)
        x, y = box[:, 0].min(), box[:, 1].min()
        cv2.putText(img, f"#{t.id} {t.height_now():.1f} mm", (int(x), int(max(y - 6, 12))),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)


# ---------------- Hien thi ----------------
def height_to_colormap(height, valid):
    h8 = (np.clip(height, 0, HEIGHT_VIS_MAX_MM) * (255.0 / HEIGHT_VIS_MAX_MM)).astype(np.uint8)
    out = cv2.applyColorMap(h8, cv2.COLORMAP_TURBO)
    out[~valid] = 0
    return out


def long_side(w, h, a):
    """Hinh chu nhat OpenCV (w, h, goc) -> (dai, rong, goc canh dai trong (-90, 90])."""
    if w < h:
        w, h, a = h, w, a + 90.0
    return w, h, (a + 90.0) % 180.0 - 90.0
