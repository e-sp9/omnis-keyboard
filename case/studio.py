"""render.py の撮影セット。樹脂の色、背景、照明、現像をここで決める。

外観の図は、床から壁までひと続きの背景（コーブ）と大きなソフトボックスで撮る。
光の強さは linear で扱い、現像では中間調をそのまま通して明るい側だけを抑える。
形の寸法には関わらないので、omnis_case には置かない（コードの版の指紋に含めない）。
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np


# ---- 色 ------------------------------------------------------------------------

def plastic(rgb, roughness, specular=0.42) -> dict:
    return {"type": "principled", "base_color": {"type": "rgb", "value": list(rgb)},
            "roughness": roughness, "specular": specular}


# linear RGB。造形する部品は、キーキャップと音声入力キーを含めてすべて pla の1色。
FINISHES = {
    "black": {
        "pla": plastic([0.0342, 0.0343, 0.0350], 0.60, 0.32),
        "ball": plastic([0.0120, 0.0128, 0.0145], 0.085, 0.50),
        "switch": plastic([0.012, 0.0125, 0.014], 0.60, 0.30),
    },
    "cotton_white": {
        "pla": plastic([0.63, 0.61, 0.565], 0.62, 0.36),
        "ball": plastic([0.085, 0.088, 0.092], 0.085, 0.50),
        "switch": plastic([0.020, 0.020, 0.021], 0.60, 0.30),
    },
}
WHITE = (0.86, 0.86, 0.858)
STONE = (0.445, 0.407, 0.343)

# 灯りごとの強さ。白い樹脂は背景を石色に落とし、正面からの光を強めて面の差を出す。
PRODUCT = dict(back=0.40, over=0.28, wall=0.80, key=1.30)
SETS = {
    "black": dict(ground=WHITE, gains=PRODUCT, exposure=1.0),
    "cotton_white": dict(ground=STONE, gains=dict(back=0.30, over=0.16, wall=0.45, key=1.95), exposure=1.10),
}


# ---- 背景と照明 ------------------------------------------------------------------

def facing(mi, origin, target, up):
    """カメラの正面を +y に合わせる回転。どの向きから撮っても、背景と灯りがカメラに付いて回る。"""
    ahead = np.asarray(target, float)[:2] - np.asarray(origin, float)[:2]
    if np.linalg.norm(ahead) < 1.0:                 # 真上か真下から見るときは、画面の上を奥とする
        ahead = np.asarray(up, float)[:2]
    turn = math.degrees(math.atan2(-ahead[0], ahead[1]))
    T = mi.ScalarTransform4f
    return T().translate([float(target[0]), float(target[1]), 0.0]) @ T().rotate([0, 0, 1], turn)


def sweep(mi, path: Path, to_world, y_front=-900.0, y_back=620.0, radius=420.0, height=1700.0, half=700.0, n=64) -> dict:
    """床、曲面、壁をひと続きにした背景。"""
    a = np.linspace(0, np.pi / 2, n)
    profile = np.vstack([[y_front, 0], np.c_[y_back + radius * np.sin(a), radius * (1 - np.cos(a))],
                         [y_back + radius, height]])
    normal = np.vstack([[0, 1], np.c_[-np.sin(a), np.cos(a)], [-1, 0]])
    k = len(profile)
    points = np.vstack([np.c_[np.full(k, s * half), profile] for s in (-1, 1)])
    normals = np.vstack([np.c_[np.zeros(k), normal]] * 2)
    i = np.arange(k - 1)
    faces = np.vstack([np.c_[i, i + k, i + k + 1], np.c_[i, i + k + 1, i + 1]])
    write_ply(path, points[faces], normals[faces])
    return {"type": "ply", "filename": str(path), "to_world": to_world}


def _falloff(n=256) -> np.ndarray:
    """ソフトボックスの面の明るさ。中央が明るく、枠に向かって落ちる。平均は1。"""
    u = (np.arange(n) + 0.5) / n * 2 - 1
    x, y = np.meshgrid(u, u)
    edge = np.clip((1 - np.abs(x)) / 0.10, 0, 1) * np.clip((1 - np.abs(y)) / 0.10, 0, 1)
    a = (0.62 + 0.38 * np.exp(-(x**2 + y**2) / 0.55)) * edge**2 * (3 - 2 * edge)
    return (a / a.mean()).astype(np.float32)


def lights(mi, frame, gains: dict) -> dict:
    """gains で強さを選んだ灯り。主灯はカメラの左手前に置く。"""
    T = mi.ScalarTransform4f
    az, el = math.radians(-70), math.radians(18)
    key = np.array([0, 0, 45]) + 1650 * np.array([math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)])
    places = {   # 位置、向ける先、幅、高さ、上方向
        "back": ([0, 520, 800], [0, 0, 30], 1200, 400, [0, 0, 1]),
        "over": ([0, 0, 1000], [0, 0, 0], 700, 500, [0, 1, 0]),
        "wall": ([0, 250, 1400], [0, 1000, 250], 1400, 400, [0, 0, 1]),
        "key": (key.tolist(), [0, 0, 45], 760, 1000, [0, 0, 1]),
    }
    out = {}
    for name, gain in gains.items():
        origin, target, w, h, up = places[name]
        value = np.full((*_falloff().shape, 3), 8.0 * gain, np.float32)
        if name != "wall":                          # 壁を照らす灯りは、むらのない面にする
            value *= _falloff()[..., None]
        out[name] = {
            "type": "rectangle",
            "to_world": frame @ T().look_at(origin=origin, target=target, up=up) @ T().scale([w / 2, h / 2, 1]),
            "bsdf": {"type": "diffuse", "reflectance": {"type": "rgb", "value": 0.0}},
            "emitter": {"type": "area", "radiance": {"type": "bitmap", "bitmap": mi.Bitmap(value), "raw": True,
                                                     "wrap_mode": "clamp"}},
        }
    return out


# ---- 現像 ----------------------------------------------------------------------

def develop(linear: np.ndarray, exposure: float = 1.0) -> np.ndarray:
    """linear から8ビットのsRGBへ。いちばん明るい色の成分で肩を決めるので、色味は変わらない。"""
    x = np.maximum(linear[..., :3] * exposure, 0)
    peak = x.max(-1, keepdims=True)
    shoulder = 0.72
    soft = shoulder + (1 - shoulder) * (1 - np.exp(-np.maximum(peak - shoulder, 0) / (1 - shoulder)))
    x = np.clip(x * np.where(peak > shoulder, soft, peak) / np.maximum(peak, 1e-6), 0, 1)
    srgb = np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)
    return (srgb * 255 + 0.5).astype(np.uint8)


# ---- 面の向き --------------------------------------------------------------------

def crease(name: str) -> float:
    """この角度（度）より緩い折れ目をなめらかに描く。

    外装の面どうしは10°ほどでも折れるので、既定値を小さくして稜線を残す。
    皿のあるキーキャップと円筒のドラムだけ、曲面を分ける三角形の境目が出ない角度にする。
    """
    if name.endswith("corner_module"):
        return 12.0
    if name.startswith(("keycap_", "cap_")) or name.endswith(("caps", "stems", "voice_cap", "wheel")):
        return 26.0
    return 8.5


def corner_normals(points: np.ndarray, faces: np.ndarray, angle: float) -> tuple[np.ndarray, np.ndarray]:
    """三角形ごとの頂点と法線。隣の面との角度が angle 未満なら、角の大きさで重みを付けて平均する。"""
    tri = points[faces]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(normal, axis=1)
    keep = area > 1e-9
    faces, tri, normal = faces[keep], tri[keep], normal[keep] / area[keep, None]
    weight = np.empty(faces.shape)
    for i in range(3):
        u, v = tri[:, (i + 1) % 3] - tri[:, i], tri[:, (i + 2) % 3] - tri[:, i]
        cos = (u * v).sum(1) / np.maximum(np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1), 1e-12)
        weight[:, i] = np.arccos(np.clip(cos, -1, 1))

    # 頂点を共有する面の組をすべて並べる
    vertex, face = faces.reshape(-1), np.repeat(np.arange(len(faces)), 3)
    order = np.argsort(vertex, kind="stable")
    start = np.searchsorted(vertex[order], np.arange(len(points) + 1))
    count = np.diff(start)[vertex]
    corner = np.repeat(np.arange(len(vertex)), count)
    step = np.arange(count.sum()) - np.repeat(np.cumsum(count) - count, count)
    near = order[start[vertex[corner]] + step]
    smooth = (normal[face[corner]] * normal[face[near]]).sum(1) > math.cos(math.radians(angle))
    corner, near = corner[smooth], near[smooth]
    out = np.stack([np.bincount(corner, normal[face[near], k] * weight.reshape(-1)[near], len(vertex))
                    for k in range(3)], 1)
    out /= np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-12)
    return tri, out.reshape(-1, 3, 3)


def write_ply(path: Path, points: np.ndarray, normals: np.ndarray) -> None:
    """頂点を共有しない三角形と、その法線を書く。"""
    data = np.concatenate([points.reshape(-1, 3), normals.reshape(-1, 3)], 1).astype("<f4")
    faces = np.empty(len(data) // 3, dtype=[("n", "u1"), ("i", "<i4", 3)])
    faces["n"], faces["i"] = 3, np.arange(len(data)).reshape(-1, 3)
    header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(data)}",
              *(f"property float {k}" for k in ("x", "y", "z", "nx", "ny", "nz")),
              f"element face {len(faces)}", "property list uchar int vertex_indices", "end_header", ""]
    path.write_bytes("\n".join(header).encode() + data.tobytes() + faces.tobytes())
