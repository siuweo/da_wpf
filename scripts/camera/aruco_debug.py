"""Debug bang marker ArUco dan TREN MAT VAT: tim vat bang marker thay cho bo tach vat (depth + mau).

1. Tao file in (dan len tam mat tren vat, canh marker song song canh vat):
       python camera/aruco_debug.py                 -> scripts/aruco_markers/ (PDF A4 + PNG tung marker)
   In 100 % (Actual size, KHONG "Fit to page"), do lai thanh 100 mm tren trang.
2. Chay:
       python camera/camera_service.py --aruco          MARKER = VAT: robot gap theo tam + goc marker,
                                                        vat khong co marker bi bo qua
       python camera/camera_service.py --aruco compare  robot dung bo tach vat nhu binh thuong, chi do lech
                                                        hinh chu nhat - marker (dong [ARUCO], scripts/aruco_log.csv)

Vi tri marker tinh y het lenh 'calibrate_cam2robot.py check' (tam = giao 2 duong cheo, Z = depth tren marker).
ID 10-15: khac tam hieu chinh (0-5). Cung tu dien DICT_4X4_50.
"""

import argparse
import struct
import sys
import zlib
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calibrate_cam2robot import ARUCO_DICT, DEPTH_AREA, deproject, make_detector, marker_center  # noqa: E402

OUT_DIR = Path(__file__).resolve().parent.parent / "aruco_markers"
IDS = range(10, 16)
STICKER_MM = 42.0          # kieu "sticker42": ca mieng giay 42x42 mm, o den 32 mm + vien trang 5 mm
BLACK_IN_STICKER_MM = 32.0
BLACK_MM = 42.0            # kieu "black42": o den 42x42 mm, cat o 54 mm (phai con vien trang)
BLACK_CUT_MM = 54.0


class MarkerReader:
    """Tim marker ID trong IDS (bo qua tam hieu chinh 0-5) trong 1 frame cua camera service (chi co depth trong ROI)."""

    def __init__(self):
        self.det = make_detector()

    def _detect(self, color):
        corners, ids, _ = self.det.detectMarkers(color)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64)) for c, i in zip(corners, ids.ravel()) if int(i) in IDS]

    @staticmethod
    def _inner(c, uv, sl):
        """Mask (vung ROI) phan giua marker, noi lay depth."""
        y0, x0 = sl[0].start, sl[1].start
        mask = np.zeros((sl[0].stop - y0, sl[1].stop - x0), np.uint8)
        poly = (c - uv) * DEPTH_AREA + uv - (x0, y0)
        cv2.fillConvexPoly(mask, poly.round().astype(np.int32), 1)
        area = DEPTH_AREA ** 2 * cv2.contourArea(c.astype(np.float32))
        return mask > 0, area

    def read(self, color, z_roi_mm, sl, intr):
        """--aruco compare: danh sach {"id", "uv", "xyz" (mm, he camera), "corners"}."""
        out = []
        for mid, c in self._detect(color):
            uv = marker_center(c)
            mask, area = self._inner(c, uv, sl)
            z = z_roi_mm[mask & ~np.isnan(z_roi_mm)]
            if len(z) >= 0.5 * area:                           # depth thieu / da ra khoi ROI -> bo frame nay
                out.append({"id": mid, "uv": uv, "corners": c,
                            "xyz": deproject(intr, uv[0], uv[1], float(np.median(z)))})
        return out

    def objects(self, color, result, sl):
        """--aruco: MOI MARKER LA 1 VAT, cung dinh dang voi mh.Detector (Tracker + RobotLink dung nhu vat thuong).
        Tam = giao 2 duong cheo marker, goc = canh marker, chieu cao = trung vi depth tren marker so voi bang tai."""
        out = []
        y1, x1, y2, x2 = sl[0].start, sl[1].start, sl[0].stop - 1, sl[1].stop - 1
        for mid, c in self._detect(color):
            uv = marker_center(c)
            mask, area = self._inner(c, uv, sl)
            hs = result["height"][mask & result["valid"]]
            if len(hs) < 0.5 * area:
                continue
            e = (c[1] - c[0]) + (c[2] - c[3])
            side = float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)))
            h, u, v = float(np.median(hs)), int(round(uv[0])), int(round(uv[1]))
            vi, ui = min(max(v, y1), y2) - y1, min(max(u, x1), x2) - x1
            inside = c[:, 0].min() > x1 and c[:, 0].max() < x2 and c[:, 1].min() > y1 and c[:, 1].max() < y2
            out.append({"h": h, "hp": h, "x": u, "y": v, "z": float((1.0 - h / result["d"]) / result["inv_fit"][vi, ui]),
                        "px": int(round(side * side)), "border": not inside, "mask_src": "aruco", "marker": mid,
                        "rect": ((float(uv[0]), float(uv[1])), (side, side), float(np.degrees(np.arctan2(e[1], e[0]))))})
        return out


# ---------------------------------------------------------------------------
# File in
# ---------------------------------------------------------------------------
def modules(mid):
    """Marker 6x6 o (ke ca vien den): True = o den."""
    return cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(ARUCO_DICT), mid, 6) < 128


def write_png(path, img, dpi):
    """PNG co ghi dpi (pHYs) de phan mem in dung kich thuoc that."""
    data = cv2.imencode(".png", img)[1].tobytes()
    ppm = round(dpi / 0.0254)
    body = b"pHYs" + struct.pack(">IIB", ppm, ppm, 1)
    chunk = struct.pack(">I", 9) + body + struct.pack(">I", zlib.crc32(body))
    path.write_bytes(data[:33] + chunk + data[33:])            # ngay sau IHDR


def marker_png(mid, black_mm, cut_mm, dpi):
    mod = round(black_mm / 6 * dpi / 25.4)
    n = round(cut_mm * dpi / 25.4)
    img = np.full((n, n), 255, np.uint8)
    blk = np.kron(np.where(modules(mid), 0, 255).astype(np.uint8), np.ones((mod, mod), np.uint8))
    o = (n - blk.shape[0]) // 2
    img[o:o + blk.shape[0], o:o + blk.shape[1]] = blk
    return img


def pdf_page(black_mm, cut_mm, ids, cols):
    """Noi dung 1 trang A4 (vector, don vi mm)."""
    ops = ["2.834646 0 0 2.834646 0 0 cm"]                    # 1 don vi = 1 mm, goc duoi trai
    text = lambda x, y, size, s: ops.append(f"BT /F1 {size} Tf {x:.2f} {y:.2f} Td ({s}) Tj ET")
    # vach kiem tra: phai dai dung 100 mm sau khi in
    ops.append("0.3 w 15 272 m 115 272 l S 15 270 m 15 274 l S 115 270 m 115 274 l S")
    cell_w, cell_h, m = 180.0 / cols, cut_mm + 10, black_mm / 6
    for k, mid in enumerate(ids):
        r, c = divmod(k, cols)
        cx, cy = 15 + cell_w * (c + 0.5), 262 - cell_h * r - cut_mm / 2
        x0, y0 = cx - cut_mm / 2, cy - cut_mm / 2
        ops.append(f"0.6 G 0.15 w {x0:.3f} {y0:.3f} {cut_mm:g} {cut_mm:g} re S 0 G")          # duong cat
        bx, top = cx - black_mm / 2, cy + black_mm / 2
        mods = modules(mid)
        for i in range(6):                                    # gop o den lien ke -> khong co khe trang khi in
            j = 0
            while j < 6:
                e = j
                while e < 6 and mods[i, e]:
                    e += 1
                if e > j:
                    ops.append(f"{bx + j * m:.4f} {top - (i + 1) * m:.4f} {(e - j) * m:.4f} {m + 0.01:.4f} re f")
                j = max(e, j + 1)
        text(x0, y0 - 3.8, 3, f"ID {mid}")
    return "\n".join(ops).encode("ascii")


def write_pdf(path, pages):
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
            b"<< /Type /Pages /Kids [" + b" ".join(b"%d 0 R" % (4 + 2 * i) for i in range(len(pages)))
            + b"] /Count %d >>" % len(pages),
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    for i, s in enumerate(pages):
        objs.append(b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595.276 841.890] /Contents %d 0 R "
                    b"/Resources << /Font << /F1 3 0 R >> >> >>" % (5 + 2 * i))
        objs.append(b"<< /Length %d >>\nstream\n" % len(s) + s + b"\nendstream")
    out, pos = b"%PDF-1.4\n", []
    for i, o in enumerate(objs, 1):
        pos.append(len(out))
        out += b"%d 0 obj\n" % i + o + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1) + b"".join(b"%010d 00000 n \n" % p for p in pos)
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    path.write_bytes(out)


def main():
    ap = argparse.ArgumentParser(description="Tao marker ArUco de dan len vat (PDF A4 + PNG).")
    ap.add_argument("--out", type=Path, default=OUT_DIR)
    ap.add_argument("--dpi", type=int, default=600, help="cho PNG")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    kinds = (("sticker42", BLACK_IN_STICKER_MM, STICKER_MM, list(IDS) * 2, 3),
             ("black42", BLACK_MM, BLACK_CUT_MM, list(IDS), 3))
    for name, black, cut, ids, cols in kinds:
        write_pdf(args.out / f"{name}_A4.pdf", [pdf_page(black, cut, ids, cols)])
        for mid in IDS:
            write_png(args.out / f"{name}_id{mid}.png", marker_png(mid, black, cut, args.dpi), args.dpi)
    print(f"Da tao marker ID {IDS[0]}..{IDS[-1]} trong {args.out}")


if __name__ == "__main__":
    main()
