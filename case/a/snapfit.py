"""トラックボールカップの爪を載せた片持ちの梁の固さと、爪を押し込む力・抜けにくさ・ひずみを見積もる（任意）。

    .venv/bin/python snapfit.py               # stl/ の right_ball_cup.stl
    .venv/bin/python snapfit.py --h 0.15      # 要素を細かくする（時間がかかる）
    .venv/bin/python snapfit.py --stl ~/omnis-hole142

納める right_ball_cup.stl を、梁のまわり（カップの座標の +x の側）だけ一辺 h mm の立方体の要素に分け、3 次元の
有限要素法（8 節点の六面体、線形弾性、PLA の弾性率 3000 MPa、ポアソン比 0.35）で解く。梁はベゼル、フレア、
フランジの外面に沿って折れた板なので、平らな梁の式より固く、爪がベゼルの縁にあるのでねじれも入る。要素の外の
カップ（箱の x の小さい面、y の小さい面、z の大きい面）は動かないとし、爪の頂上の節点に内向きの力を均等に掛けて、
爪の内向きのたわみから梁の固さ（N/mm）を出す。

押し込む力と抜けにくさは、爪の面の傾き（差し込む向きからの角度 θ）と摩擦角 φ から、横の力 × tan(θ + φ) で出す。
θ + φ が 90° を超えると、軸の向きに押し引きするだけでは動かない。寸法は build.json の記録から読む。

外すときに梁を内へ寄せる量も出す。梁の上端の近く（上端から PINCH_Y mm）のフランジの外面を、ファセットの外面から
フレアの奥の端（wall + 3.0 mm）から PINCH_Z mm の範囲で内へ押し、押した所と爪がどれだけ動くかを比べる。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from omnis_a import geom, manifest, parts  # noqa: E402

E_PLA, NU_PLA = 3000.0, 0.35     # MPa
FRICTIONS = (0.2, 0.3, 0.4)
PINCH_Y = 3.0                     # 梁の上端から、押す範囲の長さ（mm）
PINCH_Z = 3.2                     # フランジの外面の、フレアの奥の端から押す範囲の長さ（mm）


def _bmat(xi: tuple, h: float) -> np.ndarray:
    corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float)
    s = 2.0 * corners - 1.0
    dn = np.zeros((8, 3))
    for i in range(8):
        for d in range(3):
            v = s[i, d] / 8.0
            for e in range(3):
                if e != d:
                    v *= 1.0 + s[i, e] * xi[e]
            dn[i, d] = v * 2.0 / h
    b = np.zeros((6, 24))
    for i in range(8):
        b[0, 3 * i], b[1, 3 * i + 1], b[2, 3 * i + 2] = dn[i]
        b[3, 3 * i], b[3, 3 * i + 1] = dn[i, 1], dn[i, 0]
        b[4, 3 * i + 1], b[4, 3 * i + 2] = dn[i, 2], dn[i, 1]
        b[5, 3 * i], b[5, 3 * i + 2] = dn[i, 2], dn[i, 0]
    return b


def _element(h: float) -> tuple[np.ndarray, np.ndarray]:
    lam = E_PLA * NU_PLA / ((1 + NU_PLA) * (1 - 2 * NU_PLA))
    mu = E_PLA / (2 * (1 + NU_PLA))
    d = np.zeros((6, 6))
    d[:3, :3] = lam
    d[np.arange(3), np.arange(3)] += 2 * mu
    d[3:, 3:] = np.eye(3) * mu
    g = 1.0 / math.sqrt(3.0)
    ke = sum(_bmat((a, b, c), h).T @ d @ _bmat((a, b, c), h) * (h / 2.0) ** 3
             for a in (-g, g) for b in (-g, g) for c in (-g, g))
    return ke, _bmat((0.0, 0.0, 0.0), h)


def _inside(polys: list, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    flag = np.zeros(x.shape, dtype=bool)
    for poly in polys:
        for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
            cross = (y0 > y) != (y1 > y)
            if cross.any():
                flag ^= cross & (x < x0 + (y - y0) * (x1 - x0) / (y1 - y0 + 1e-300))
    return flag


def beam_stiffness(cup: Manifold, p, h: float) -> dict:
    """梁の固さ（N/mm）と、爪を ball_snap だけたわませたときのひずみ（要素ごとの主ひずみの絶対値）。"""
    w, w_fl = p.ball_win_hw - p.ball_cup_gap, p.ball_win_hw + p.ball_flange
    x_lo, x_hi = w - 2.6, w_fl + 1.0
    y_lo, y_hi = parts.FLEX_Y[0] - 3.0, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT + 1.0
    z_hi = parts.ball_cup_flange_top_z(p) + 0.7
    nx, ny, nz = (int(round((x_hi - x_lo) / h)), int(round((y_hi - y_lo) / h)), int(round(z_hi / h)))
    gx, gy = np.meshgrid(x_lo + (np.arange(nx) + 0.5) * h, y_lo + (np.arange(ny) + 0.5) * h, indexing="ij")
    local = cup ^ geom.box(x_lo - 1.0, x_hi + 1.0, y_lo - 1.0, y_hi + 1.0, -1.0, z_hi + 1.0)
    occ = np.zeros((nx, ny, nz), dtype=bool)
    for k in range(nz):
        polys = geom.polygons(local.slice((k + 0.5) * h))
        if polys:
            occ[:, :, k] = _inside(polys, gx, gy)
    cells = np.argwhere(occ)
    corner = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    ids = np.stack([((cells[:, 0] + c[0]) * (ny + 1) + cells[:, 1] + c[1]) * (nz + 1) + cells[:, 2] + c[2] for c in corner], axis=1)
    used, conn = np.unique(ids, return_inverse=True)
    conn = conn.reshape(ids.shape)
    i, j, k = used // ((ny + 1) * (nz + 1)), (used // (nz + 1)) % (ny + 1), used % (nz + 1)
    dofs = (conn[:, :, None] * 3 + np.arange(3)).reshape(len(cells), 24)
    ke, b_centre = _element(h)
    free = np.repeat(~((i == 0) | (j == 0) | (k == nz)), 3)
    x, y, z = x_lo + i * h, y_lo + j * h, k * h
    load = (x > w + 0.05) & (y >= parts.SNAP_Y[0]) & (y <= parts.SNAP_Y[1]) & (z <= 1.6)
    z_flare = p.wall + 3.0
    pinch = ((x >= w_fl - 0.25) & (y >= parts.FLEX_Y[1] - PINCH_Y) & (y <= parts.FLEX_Y[1])
             & (z >= z_flare) & (z <= z_flare + PINCH_Z))
    diag = np.zeros(len(used) * 3)
    np.add.at(diag, dofs, np.broadcast_to(np.diag(ke), dofs.shape))
    inv = np.where(free, 1.0 / np.where(diag > 0.0, diag, 1.0), 0.0)

    def stiff(u: np.ndarray) -> np.ndarray:
        out = np.zeros_like(u)
        np.add.at(out, dofs, u[dofs] @ ke.T)
        out[~free] = 0.0
        return out

    def solve(where: np.ndarray) -> tuple[np.ndarray, int]:
        f = np.zeros(len(used) * 3)
        f[np.flatnonzero(where) * 3] = -1.0 / where.sum()        # 合わせて 1 N、内向き（-x）
        u, r = np.zeros_like(f), np.where(free, f, 0.0)
        zv = inv * r
        d = zv.copy()
        rz, r0 = r @ zv, math.sqrt(r @ r)
        steps = 0
        while steps < 30000 and math.sqrt(r @ r) > 1e-8 * r0:
            kd = stiff(d)
            a = rz / (d @ kd)
            u += a * d
            r -= a * kd
            zv = inv * r
            rz, rz_old = r @ zv, rz
            d = zv + (rz / rz_old) * d
            steps += 1
        return u, steps

    def moved(u: np.ndarray, where: np.ndarray) -> float:
        return -float(u[np.flatnonzero(where) * 3].mean())

    u, steps = solve(load)
    deflection = moved(u, load)
    eps = (u[dofs] * (p.ball_snap / deflection)) @ b_centre.T
    tensor = np.zeros((len(cells), 3, 3))
    tensor[:, 0, 0], tensor[:, 1, 1], tensor[:, 2, 2] = eps[:, 0], eps[:, 1], eps[:, 2]
    tensor[:, 0, 1] = tensor[:, 1, 0] = eps[:, 3] / 2.0
    tensor[:, 1, 2] = tensor[:, 2, 1] = eps[:, 4] / 2.0
    tensor[:, 0, 2] = tensor[:, 2, 0] = eps[:, 5] / 2.0
    strain = np.abs(np.linalg.eigvalsh(tensor)).max(axis=1)
    v, more = solve(pinch)
    return {"k": 1.0 / deflection, "strain": strain, "elements": len(cells), "steps": steps + more,
            "pinch_ratio": moved(v, load) / moved(v, pinch), "pinch_force": p.ball_snap / moved(v, load)}


def lug_angles(p) -> tuple[float, float]:
    """爪の手前のリードインと奥の肩が、差し込む向き（カップの座標の z）となす角（度）。"""
    lug = max(parts.ball_snap_detents(p).decompose(), key=lambda m: m.bounding_box()[3])
    v = np.asarray(lug.to_mesh().vert_properties)[:, :3]
    x_in, x_out = v[:, 0].min(), v[:, 0].max()
    z_in, z_out = v[np.abs(v[:, 0] - x_in) < 1e-6, 2], v[np.abs(v[:, 0] - x_out) < 1e-6, 2]
    return (math.degrees(math.atan2(x_out - x_in, z_out.min() - z_in.min())),
            math.degrees(math.atan2(x_out - x_in, z_in.max() - z_out.max())))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--h", type=float, default=0.2, help="要素の一辺（mm）")
    args = ap.parse_args()
    stl = args.stl.expanduser().resolve()
    p = manifest.params_of(stl, "right_ball_cup.stl")
    mesh = trimesh.load(stl / "right_ball_cup.stl")
    cup = Manifold(Mesh(vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
                        tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))
    t0 = time.time()
    got = beam_stiffness(cup, p, args.h)
    lead, shoulder = lug_angles(p)
    lateral = got["k"] * p.ball_snap
    print(f"要素の一辺 {args.h:g} mm、要素 {got['elements']} 個、反復 {got['steps']} 回、{time.time() - t0:.0f} 秒")
    print(f"梁の固さ（爪を内へ押す向き）: {got['k']:.1f} N/mm。爪の掛かり {p.ball_snap:g} mm ぶんたわませる横の力: 片側 {lateral:.1f} N")
    print(f"爪の面の傾き（差し込む向きから）: 手前のリードイン {lead:.1f}°、奥の肩 {shoulder:.1f}°")
    for mu in FRICTIONS:
        phi = math.degrees(math.atan(mu))
        push = lateral * math.tan(math.radians(lead + phi))
        hold = "動かない" if shoulder + phi >= 90.0 else f"{lateral * math.tan(math.radians(shoulder + phi)):.0f} N"
        print(f"  摩擦係数 {mu:g}: 押し込む力 片側 {push:.0f} N、内へ引いて抜く力 片側 {hold}")
    print(f"  摩擦なし: 内へ引いて抜く力 片側 {lateral * math.tan(math.radians(shoulder)):.0f} N")
    s = got["strain"] * 100.0
    print(f"爪を {p.ball_snap:g} mm たわませたときの主ひずみ: 要素の 99% で {np.percentile(s, 99):.2f}% 以下、99.9% で "
          f"{np.percentile(s, 99.9):.2f}% 以下、いちばん大きい要素 {s.max():.2f}%（スリットの下端の直角の角。要素を細かく"
          "するほど上がる応力集中）")
    ratio = got["pinch_ratio"]
    print(f"梁の上端から {PINCH_Y:g} mm、ファセットの外面から {p.wall + 3.0:g}〜{p.wall + 3.0 + PINCH_Z:g} mm 奥のフランジの外面を内へ押す: "
          f"0.5 mm 寄せると爪は {0.5 * ratio:.2f} mm 動く。爪を {p.ball_snap:g} mm 寄せるには、押す所を {p.ball_snap / ratio:.2f} mm、"
          f"片側 {got['pinch_force']:.0f} N")


if __name__ == "__main__":
    main()
