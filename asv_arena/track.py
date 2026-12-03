"""Geometri lintasan ASV KKI 2026 (Gambar 1 panduan), diukur dari gambar.

Skala gambar: kolam kiri 30 m x 30 m  ->  12.27 px per meter.
Koordinat dunia (meter): pusat arena 60x30 m = (0,0), x ke kanan, y ke atas.
Kolam kiri = x -30..0 (dipakai robot), kolam kanan = cerminan (x -> -x).
"""
import math
import numpy as np

PX_PER_M = 12.27


def px2w(px, py):
    return ((px - 73) / PX_PER_M - 30.0, (457 - py) / PX_PER_M - 15.0)


# ---- bola apung: 10 pasang, merah di sisi KIRI arah gerak, hijau di KANAN ----
_TOP_X = [297, 274, 251, 228]  # urutan sesuai arah gerak (kanan -> kiri)
_GREEN_PX = ([(399, 263), (383, 297), (396, 337)][::-1]        # sisi kanan
             + [(x, 162) for x in _TOP_X]                       # atas
             + [(119, 230), (101, 271), (98, 311)])             # sisi kiri
_RED_PX = ([(378, 260), (362, 297), (374, 337)][::-1]
           + [(x, 184) for x in _TOP_X]
           + [(141, 234), (122, 272), (120, 308)])
GREEN_BUOYS = [px2w(*p) for p in _GREEN_PX]
RED_BUOYS = [px2w(*p) for p in _RED_PX]

# ---- 3 bola docking biru, jarak antar pusat 0.30 m (Panduan 4.4.2 no.5) ----
_dx, _dy = px2w(377, 428)
DOCK_BALLS = [(_dx, _dy + o) for o in (-0.30, 0.0, 0.30)]
DOCK_BOX = px2w(388, 428)          # badan dermaga (1.6 x 2.0 m)
DOCK_SIZE = (1.6, 2.0)

# ---- kotak misi imaging ----
SURFACE_BOX = px2w(171, 416)       # kotak hijau: foto permukaan
UNDERWATER_BOX = px2w(138, 380)    # kotak biru: foto bawah air (ditaruh -0.4 m)
BOX_SIZE = (1.6, 1.0)

START = px2w(388, 402)
START_YAW = math.pi / 2            # menghadap +y (panah di gambar mengarah ke atas)

# ---- waypoint jalur tengah (titik tengah antar-gerbang + titik kurva) ----
_WP_PX = [
    (388, 402), (391, 370), (388, 337), (372, 297), (388, 262),
    (396, 235), (385, 205), (350, 184), (320, 176),
    (297, 173), (274, 173), (251, 173), (228, 173),
    (190, 180), (155, 197), (130, 232), (111, 271), (109, 310),
    (108, 350), (138, 380),            # <- kotak biru (underwater)
    (171, 416),                        # <- kotak hijau (surface)
    (215, 424), (260, 434), (320, 438), (355, 433), (369, 428),
]
WAYPOINTS = [px2w(*p) for p in _WP_PX]
DOCK_TARGET = (DOCK_BALLS[1][0] - 0.55, DOCK_BALLS[1][1])

# zona foto: (nama, pusat, topik kamera)
PHOTO_ZONES = [
    ("underwater", UNDERWATER_BOX, "/camera/underwater/image"),
    ("surface", SURFACE_BOX, "/camera/surface/image"),
]


def smooth_path(step=0.1):
    """Catmull-Rom melalui WAYPOINTS -> polyline rapat (N x 2)."""
    P = np.array(WAYPOINTS, float)
    P = np.vstack([P[0], P, P[-1]])
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        n = max(2, int(np.linalg.norm(p2 - p1) / step))
        for t in np.linspace(0, 1, n, endpoint=False):
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t
                       + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t ** 2
                       + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(P[-2])
    return np.array(out)
