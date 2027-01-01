"""アッパーケースとボトムベースが1つの多面体に見えるかを、2つのSTLの三角形から測る。

合わせ目の辺ごとに、その辺を持つ三角形から上下の平面を求め、同じ平面に載る三角形を集めて面とみなす。
離れた2つの高さの最外点を結ぶだけでは、2面が交わる稜線も面に見えてしまうので使わない。

- 上下の面の傾きが符号まで含めて一致し、合わせ目の高さでボトムベースが控えの分だけ内側にある。
- ボトムベースのどの点も、アッパーケースの面を下へ延ばした平面より控えの分だけ内側にある。
- 内へすぼまる5面は机まで1枚で続く。
- 残る7面のうち6面は、足もとの同じ高さの辺で内へ折れる。折り目の辺は、上下の三角形が両端の頂点をともに共有する辺だけを
  つないで測る。頂点だけで接する所は辺に数えない。
- 合わせ目、折り目、机ぎわ、稜線の辺は、長さではなく、切れ目なく続く区間の本数と両端の座標で比べる。基準の区間は、隣り合う面の
  平面から求める。片端から欠けると残った頂点の両端も一緒に縮み、長さの合計は離れた所の欠けと肉付きで打ち消し合うため、
  どちらも基準にしない。奥のアッパーケースだけは、背面の窓の設計位置で2本に分ける。面の面積も、隣り合う面の平面から求めた値と比べる。
- 小指側の手前の角だけは、折り目のすぐ上で1点に狭まり、その下は両隣の面の稜線になる。
- 机ぎわが最大幅より引っ込む。
さらに、アッパーケースの外へ出る上向きの棚がないことを面の向きと実断面から確かめる。右手のSTLは鏡映を戻した机座標で渡す。
"""

import math
from typing import NamedTuple

import numpy as np
from manifold3d import CrossSection, FillRule

from . import geom, rear

SAME_PLANE = 0.10           # 合わせ目の上下を同じ平面とみなす傾きの差（度）
INWARD = 1.0                # これより内へすぼまる面は、折らずに机まで下ろす（度）
FOLD = (30.0, 45.0)         # 足もとの折り返しの傾き。上限は支えなしで印刷できる角度（鉛直から、度）
MIN_TUCK = 1.5              # 机ぎわを、真上から見た外形より引っ込める量の下限（mm）
LEDGE = 30.0                # 鉛直からこれより寝た上向きの面を棚とみなす（度）
SHELF = 1e-3                # 上から見える棚の面積の上限。STLの丸めぶん（mm²）
SKIN = 0.01                 # 実断面で棚を確かめる高さの、合わせ目からの差（mm）
REVEAL_TOL = 0.001          # 合わせ目へ外挿した控えの、設計値との差（mm）
ON_PLANE = 2e-3             # 同じ平面に載る頂点とみなす距離（mm）
LEVEL = 1e-3                # 同じ高さ、同じ端とみなす差（mm）
SAME_YAW = 1.0              # 上下の面を対応させる向きの差（度）
MIN_EDGE = 1.0              # 切れ目なく続く辺の長さの下限（mm）
MIN_AREA = 1.0              # 折り返しの面積の下限（mm²）
AREA_TOL = 0.005            # 面の面積の、隣り合う面の平面から求めた値との差（mm²）
RIDGE = 0.1                 # 角の面が1点に狭まる高さの、折り目からの上限（mm）
KINDS = {"desk": 5, "fold": 6, "ridge": 1}
UP = np.array([0.0, 0.0, 1.0])
LINES = {
    "case": "合わせ目の高さでアッパーケースの辺",
    "bottom": "合わせ目の高さでボトムベースの辺",
    "fold": "折り目で上下の面が続けて共有する辺",
    "upper": "折り目で上の面の下端の辺",
    "lower": "折り目で下の面の上端の辺",
    "desk": "机ぎわで続く辺",
    "ridge": "1点に狭まる高さから机まで続く稜線",
}


class Mesh:
    """STLの三角形と、その法線、面積。"""

    def __init__(self, solid):
        mesh = solid.to_mesh()
        self.points = np.asarray(mesh.vert_properties, dtype=float)[:, :3]
        self.tri = np.asarray(mesh.tri_verts)
        corner = self.points[self.tri]
        normal = np.cross(corner[:, 1] - corner[:, 0], corner[:, 2] - corner[:, 0])
        size = np.linalg.norm(normal, axis=1)
        self.area = size / 2.0
        self.normal = normal / np.maximum(size, 1e-300)[:, None]

    def face(self, ids) -> "Face | None":
        """ids のうちいちばん大きい三角形と、同じ平面に載る三角形をすべて集めた面。"""
        if not len(ids):
            return None
        seed = ids[int(self.area[ids].argmax())]
        n, d = self.normal[seed], float(self.normal[seed] @ self.points[self.tri[seed, 0]])
        flat = (np.abs(self.points @ n - d) < ON_PLANE)[self.tri].all(axis=1) & (self.normal @ n > 0.99)
        ids = np.flatnonzero(flat)
        n = geom.unit((self.normal[ids] * self.area[ids, None]).sum(axis=0))
        points = self.points[np.unique(self.tri[ids])]
        return Face(n, float(np.median(points @ n)), float(self.area[ids].sum()), points, ids)

    def touching(self, points) -> np.ndarray:
        """points のどれかを頂点に持つ三角形。"""
        near = np.linalg.norm(self.points[:, None] - points[None], axis=2).min(axis=1) < LEVEL
        return near[self.tri].any(axis=1)

    def edges(self, face, z=None) -> set[tuple[int, int]]:
        """面の三角形の辺を、両端の頂点番号の組で返す。z を渡すと、両端がその高さにある辺だけにする。"""
        pairs = np.sort(self.tri[face.ids][:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
        if z is not None:
            pairs = pairs[(np.abs(self.points[pairs, 2] - z) < LEVEL).all(axis=1)]
        return set(map(tuple, pairs.tolist()))

    def runs(self, edges, axis) -> list[tuple[float, float]]:
        """1本の直線に載る辺をつないだ、切れ目なく続く区間ごとの、向き axis の始点と終点の座標。"""
        at = self.points @ axis
        out = []
        for a, b in sorted(sorted((float(at[i]), float(at[j]))) for i, j in edges):
            if out and a <= out[-1][1]:
                out[-1][1] = max(out[-1][1], b)
            else:
                out.append([a, b])
        return [(a, b) for a, b in out]

    def shared(self, axis, z, *faces) -> list[tuple[float, float]]:
        """faces のすべてが高さ z で共有する辺の区間。面が1つなら、その面が高さ z に持つ辺の区間。"""
        if any(f is None for f in faces):
            return []
        return self.runs(set.intersection(*(self.edges(f, z) for f in faces)), axis)

    def twin(self, face) -> "Face | None":
        """face と同じ向きの面。"""
        if face is None:
            return None
        return self.face(np.flatnonzero(self.normal @ face.n > 1.0 - 1e-6))


class Face(NamedTuple):
    n: np.ndarray
    d: float
    area: float
    points: np.ndarray
    ids: np.ndarray

    @property
    def lean(self) -> float:
        """下へ行くほど奥へ入る向きを正とする、鉛直からの傾き（度）。"""
        return math.degrees(math.asin(-float(self.n[2])))

    @property
    def yaw(self) -> float:
        return math.degrees(math.atan2(self.n[1], self.n[0]))

    def reach(self, z, flat) -> float:
        """面を高さ z まで延ばした直線が、水平な向き flat へ出る距離。"""
        return (self.d - float(self.n[2]) * z) / float(self.n[:2] @ flat)

    @property
    def along(self) -> np.ndarray:
        """面に沿う水平な向き。"""
        return np.array([-self.n[1], self.n[0], 0.0]) / math.hypot(*self.n[:2])

    def corners(self, z) -> tuple[float, np.ndarray]:
        """高さ z にある頂点と、その両端の距離。間に辺があるとは限らない。"""
        on = self.points[np.abs(self.points[:, 2] - z) < LEVEL]
        return float(np.ptp(on @ self.along)) if len(on) else 0.0, on


class Line(NamedTuple):
    """1本の直線に載る辺。座標はどれも、同じ向きへ測った値（mm）。"""
    runs: list[tuple[float, float]]     # STLの辺が切れ目なく続く区間
    ends: tuple[float, float]           # その高さに残る頂点の両端
    ideal: list[tuple[float, float]]    # 隣り合う面の平面と、窓の設計位置から求めた区間

    @property
    def fits(self) -> bool:
        """区間の本数が同じで、どの区間の始点と終点も1つずつ一致し、その外に頂点がないか。"""
        if not self.ideal or len(self.runs) != len(self.ideal):
            return False
        gaps = np.abs(np.subtract([*self.runs, self.ends], [*self.ideal, (self.ideal[0][0], self.ideal[-1][1])]))
        return bool((gaps < LEVEL).all()) and all(b - a >= MIN_EDGE for a, b in self.runs)

    def text(self) -> str:
        found, ideal = ("、".join(f"{a:.3f}〜{b:.3f}" for a, b in runs) or "なし" for runs in (self.runs, self.ideal))
        return f"続く区間 {found}、頂点の両端 {self.ends[0]:.3f}〜{self.ends[1]:.3f}、求めた区間 {ideal}。単位はmm"


def ends(axis, z, *faces) -> tuple[float, float]:
    """faces が高さ z に持つ頂点の、向き axis の両端の座標。頂点がなければ、どの値とも一致しない nan。"""
    at = np.concatenate([np.zeros(0), *(f.corners(z)[1] @ axis for f in faces if f is not None)])
    return (float(at.min()), float(at.max())) if len(at) else (math.nan, math.nan)


def whole_faces(faces, low, high) -> Mesh:
    """測った面の平面だけで囲んだ、高さ low から high までの凸な立体。

    辺の区間と面積の基準にする。平面は面の一部が欠けても動かないので、欠けた面でも、欠ける前の辺の両端と面積が分かる。
    """
    planes = [geom.Plane(f.n, f.d) for f in faces if f is not None]
    return Mesh(geom.convex((*planes, geom.Plane((0, 0, -1), -low), geom.Plane((0, 0, 1), high))))


def turn(a, b) -> float:
    """2つの向きの差（度）。"""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def ring(points) -> np.ndarray:
    """平面上の点を囲む凸多角形。まっすぐ続く辺は1本にまとめる。"""
    if len(points) < 3:
        return np.zeros((0, 2))
    return geom.polygons(CrossSection.hull_points(points).simplify(geom.TINY))[0]


def seam_faces(mesh, z, above) -> tuple[np.ndarray, list[tuple[np.ndarray, float, Face]]]:
    """合わせ目の輪郭と、その辺ごとの外向き、長さ、その辺を持つ面。長さ1 mm未満の辺は、角を丸める面なので除く。

    背面では、ボトムベースの窓枠がアッパーケースの開口の中を合わせ目より上へ伸びる。合わせ目をまたぐ三角形は使わない。
    """
    level = mesh.points[mesh.tri][:, :, 2]
    low, high = level.min(axis=1), level.max(axis=1)
    side = (low > z - LEVEL) & (high > z + LEVEL) if above else (high < z + LEVEL) & (low < z - LEVEL)
    rim = np.zeros(len(mesh.points), bool)
    rim[mesh.tri[side]] = True
    rim &= np.abs(mesh.points[:, 2] - z) < LEVEL
    loop = ring(mesh.points[rim, :2])
    out = []
    for a, b in zip(loop, np.roll(loop, -1, axis=0)):
        length = float(np.linalg.norm(b - a))
        if length < 1.0:
            continue
        flat = np.array([b[1] - a[1], a[0] - b[0]]) / length
        on = rim & (np.abs((mesh.points[:, :2] - a) @ flat) < geom.TINY)
        out.append((flat, length, mesh.face(np.flatnonzero(side & (on[mesh.tri].sum(axis=1) == 2)))))
    return loop, out


def shelf(foot, rim, z) -> float:
    """アッパーケースの下端 rim の外へ出た、高さ z までのボトムベースの上向きの棚の面積（mm²）。"""
    tri = foot.points[foot.tri]
    flat = (foot.normal[:, 2] > math.sin(math.radians(LEDGE))) & (tri[:, :, 2].max(axis=1) < z + geom.TINY)
    return (CrossSection([t[:, :2] for t in tri[flat]], FillRule.Positive) - rim).area()


def hem(foot, face) -> dict:
    """ボトムベースの面の下端。机まで続くか、折れるか、1点に狭まるかを、下端の頂点に触れる三角形から見分ける。"""
    low = float(face.points[:, 2].min())
    span, corners = face.corners(low)
    out = {"kind": "ridge", "low": low, "fold": None}
    if low < LEVEL:
        return out | {"kind": "desk"}
    if span < geom.TINY:
        return out
    level = np.linalg.norm(foot.normal[:, :2], axis=1)
    ahead = foot.normal[:, :2] @ geom.unit(face.n[:2]) > math.cos(math.radians(SAME_YAW)) * level
    down = foot.points[foot.tri][:, :, 2].min(axis=1) < low - LEVEL
    fold = foot.face(np.flatnonzero(foot.touching(corners) & ahead & down & (level > 0.1)))
    return out | {"kind": "fold", "fold": fold}


def folds(foot, p) -> list[Face]:
    """折り目より下だけにある外向きの斜面。合わせ目の辺をたどらず、三角形の法線だけで数える。"""
    down = -foot.normal[:, 2]
    left = ((foot.points[foot.tri][:, :, 2].max(axis=1) < p.keel_z + RIDGE) & (foot.area > 1e-6)
            & (down > math.sin(math.radians(20.0))) & (down < math.sin(math.radians(80.0))))
    # 接地輪郭の内側に収まる凹刻印の斜面は外周の折り返しではない。
    # 外周上の点は残し、合わせ目をたどる検査とは独立に調べる。
    bed = ring(foot.points[foot.points[:, 2] < LEVEL, :2])
    exterior = np.zeros(len(foot.points), bool)
    for a, b in zip(bed, np.roll(bed, -1, axis=0)):
        outward = geom.unit(np.array([b[1] - a[1], a[0] - b[0]]))
        exterior |= (foot.points[:, :2] - a) @ outward >= -ON_PLANE
    left &= exterior[foot.tri].any(axis=1)
    out = []
    while left.any():
        face = foot.face(np.flatnonzero(left))
        left[face.ids] = False
        if face.points[:, 2].max() < p.keel_z + RIDGE:
            out.append(face)
    return out


def ridge(mesh, sides) -> list[tuple[float, float]]:
    """隣り合う2つの側面が共有する稜線の、高さの区間。sides は側面ごとの、合わせ目から下の面と折り返しの面。"""
    a, b = (set().union(*(mesh.edges(f) for f in faces if f is not None)) for faces in sides)
    return mesh.runs(a & b, UP)


def window(p, side, face, z) -> tuple[float, float]:
    """背面の窓が高さ z で面 face の縁を切る、設計上の始点と終点の、面に沿う座標。右手の窓は、鏡映を戻すと左右が逆になる。"""
    hand = -1.0 if side == "right" else 1.0
    at = []
    for local in (rear.LEFT - rear.SEAM, rear.RIGHT + rear.SEAM):
        x = p.rear_origin[0] + hand * local
        at.append(float(np.array([x, (face.d - face.n[2] * z - face.n[0] * x) / face.n[1], z]) @ face.along))
    return min(at), max(at)


def complete(rows, top, foot, p, side) -> None:
    """辺ごとの実測の区間と、隣り合う面の平面から求めた本来の区間と面積を、rows に加える。"""
    seam = p.foot_h
    known = [r for r in rows if r["kind"]]
    above = whole_faces([r["face"] for r in known], seam, seam + 1.0)
    below = whole_faces([f for r in known for f in (r["under"], r["fold"])], 0.0, seam)

    def line(mesh, whole, axis, z, *faces):
        # 折り目の本来の区間は、faces の先頭に渡す上の面の下端から求める。下の面の上端は "lower" で別に比べる。
        return Line(mesh.shared(axis, z, *faces), ends(axis, z, *faces), whole.shared(axis, z, whole.twin(faces[0])))

    for i, r in enumerate(rows):
        if not r["kind"]:
            continue
        face, under, fold, low = r["face"], r["under"], r["fold"], r["low"]
        upper = line(top, above, face.along, seam, face)
        if turn(r["yaw"], 90.0) < SAME_YAW and upper.ideal:
            # 奥の面では、背面の窓がアッパーケースの下端を1か所だけ切る。
            start, stop = window(p, side, face, seam)
            upper = upper._replace(ideal=[(upper.ideal[0][0], start), (stop, upper.ideal[-1][1])])
        r["lines"] = {"case": upper, "bottom": line(foot, below, under.along, seam, under)}
        areas = [("合わせ目から下の面", under)]
        if r["kind"] == "desk":
            r["lines"]["desk"] = line(foot, below, under.along, 0.0, under)
        elif r["kind"] == "ridge":
            sides = [[rows[k % len(rows)].get(name) for name in ("under", "fold")] for k in (i - 1, i + 1)]
            corner = below.twin(under)
            r["lines"]["ridge"] = Line(ridge(foot, sides), (0.0, low),
                                       [] if corner is None else [(0.0, float(corner.points[:, 2].min()))])
        elif fold is not None:
            r["lines"] |= {"fold": line(foot, below, under.along, low, under, fold),
                           "upper": line(foot, below, under.along, low, under),
                           "lower": line(foot, below, under.along, low, fold),
                           "desk": line(foot, below, fold.along, 0.0, fold)}
            areas.append(("折り返しの面", fold))
        r["areas"] = [(name, f.area, getattr(below.twin(f), "area", 0.0)) for name, f in areas]


def measure(base, foot, p, side="left") -> tuple[list[dict], dict]:
    """アッパーケースの下端の辺ごとの値と、全体の値。base と foot は Manifold。side は背面の窓の位置だけに使う。"""
    seam = p.foot_h
    top, low = Mesh(base), Mesh(foot)
    loop, upper = seam_faces(top, seam, True)
    rim = geom.section(loop)
    shadow = np.concatenate(geom.polygons(base.project() + foot.project()))
    skin = low.points[low.points[:, 2] < seam - LEVEL]
    ground = skin[skin[:, 2] < LEVEL, :2]
    below = [f for _, _, f in seam_faces(low, seam, False)[1] if f is not None]
    rows = []
    for flat, length, face in upper:
        row = {"yaw": math.degrees(math.atan2(flat[1], flat[0])), "length": length, "kind": None,
               "tuck": float((shadow @ flat).max()) - float((ground @ flat).max())}
        rows.append(row)
        under = min(below, key=lambda f: turn(f.yaw, row["yaw"]), default=None)
        if face is None or under is None or turn(under.yaw, row["yaw"]) > SAME_YAW:
            continue
        row |= hem(low, under) | {
            "face": face, "under": under,
            "above": face.lean, "below": under.lean,
            "reveal": face.reach(seam, flat) - under.reach(seam, flat),
            # アッパーケースの面を下へ延ばした平面からの控え。ボトムベースの全高でいちばん外へ出た所を測る。
            "behind": float((face.reach(skin[:, 2], flat) - skin[:, :2] @ flat).min()),
        }
    complete(rows, top, low, p, side)
    # アッパーケースの断面は背面の開口で切れてC字になるので、凸な外形で囲む。
    outer = CrossSection.hull_points(np.concatenate(geom.polygons(base.slice(seam + SKIN))))
    whole = {
        "shelf": shelf(low, rim, seam),
        "step": (foot.slice(seam - SKIN) - outer).area(),
        "slope": (foot.trim_by_plane((0, 0, -1), -seam).project() - rim).area(),
        "folds": folds(low, p),
    }
    return rows, whole


def hem_text(row) -> str:
    if row["kind"] == "desk":
        return "なし（机まで1枚）"
    if row["kind"] == "ridge":
        return f"なし（高さ{row['low']:.2f} mmで稜線に収束）"
    if row["fold"] is None:
        return "なし"
    edge = max((b - a for a, b in row["lines"]["fold"].runs), default=0.0)
    return f"{row['fold'].lean:.1f}°（{row['fold'].area:.1f} mm²、辺 {edge:.1f} mm）"


def inspect(rep, p, side, base, foot) -> None:
    rows, whole = measure(base, foot, p, side)
    rep.add(f"## {side} アッパーケースとボトムベースのつながり")
    rep.add()
    rep.add("アッパーケースの下端の辺ごとに、上下の面の傾きを2つのSTLの三角形の法線から測った。"
            "傾きは鉛直からの角度で、正は下へ行くほど奥へ入る向き。合わせ目での控えは、"
            f"上下の面を高さ {p.foot_h:.2f} mm まで延ばして比べた値。面からの控えは、アッパーケースの面を机まで延ばした平面と"
            "ボトムベースのすき間が全高でいちばん狭い所の値。引っ込みは、真上から見た外形と机ぎわの差。")
    rep.add(f"真上から見て、アッパーケースの下端の外へ出るボトムベースの棚（鉛直から{LEDGE:g}°を超えて寝た上向きの面）は "
            f"{whole['shelf']:.4f} mm²。高さ {p.foot_h - SKIN:.2f} mm のボトムベースの断面は、高さ {p.foot_h + SKIN:.2f} mm の"
            f"アッパーケースの断面から {whole['step']:.4f} mm² はみ出す。"
            f"下へ開く壁をそのまま延ばした斜面は、高さ {p.foot_h:.2f} mm のアッパーケースの縁から {whole['slope']:.1f} mm² 外へ出る。")
    rep.add()
    rep.table(["向き", "辺の長さ（mm）", "合わせ目の上の傾き", "合わせ目の下の傾き", "足もとの折り返し",
               "合わせ目での控え（mm）", "面からの控え（mm）", "机ぎわの引っ込み（mm）"],
              [[f"{r['yaw']:.1f}°", f"{r['length']:.1f}", f"{r['above']:z.2f}°", f"{r['below']:z.2f}°", hem_text(r),
                f"{r['reveal']:.3f}", f"{r['behind']:.3f}", f"{r['tuck']:.2f}"] for r in rows if r["kind"]])
    rep.expect(whole["shelf"] < SHELF, f"{side} ボトムベースの棚が上から {whole['shelf']:.4f} mm² 見える")
    rep.expect(whole["step"] < SHELF, f"{side} 合わせ目の断面でボトムベースの棚が {whole['step']:.4f} mm² 出る")
    count = {kind: sum(r["kind"] == kind for r in rows) for kind in KINDS}
    rep.expect(count == KINDS, f"{side} 外周の面の内訳が、机まで1枚 {count['desk']}、折り返し {count['fold']}、"
                               f"稜線に収束 {count['ridge']}（{'、'.join(map(str, KINDS.values()))} のはず）")
    # 辺をたどって見つけた折り返しと、法線だけで数えた折り返しが、過不足なく対応するか。
    traced = {int(r["fold"].ids[0]) for r in rows if r.get("fold") is not None}
    counted = {int(f.ids[0]) for f in whole["folds"]}
    rep.expect(traced == counted, f"{side} 足もとの折り返しが、法線では{len(counted)}面、折り目の辺では{len(traced)}面")
    for r in rows:
        label = f"{side} 合わせ目 {r['yaw']:.1f}° の辺"
        rep.expect(r["tuck"] >= MIN_TUCK, f"{label}：机ぎわの引っ込みが {r['tuck']:.2f} mm しかない")
        if r["kind"] is None:
            rep.expect(False, f"{label}：上下で向きのそろう面がない")
            continue
        rep.expect(abs(r["below"] - r["above"]) < SAME_PLANE,
                   f"{label}：合わせ目の上の傾き {r['above']:.2f}° に対し、ボトムベースは {r['below']:.2f}°")
        rep.expect(r["above"] <= FOLD[1], f"{label}：張り出しが45°を超える")
        rep.expect(abs(r["reveal"] - p.seam_reveal) < REVEAL_TOL,
                   f"{label}：控えが {r['reveal']:.4f} mm（設計値 {p.seam_reveal:.2f}）")
        rep.expect(r["behind"] > p.seam_reveal - 0.02,
                   f"{label}：ボトムベースがアッパーケースの面の延長へ {r['behind']:.3f} mm まで近づく")
        for name, line in r["lines"].items():
            rep.expect(line.fits, f"{label}：{LINES[name]}が、隣の面から求めた区間と合わない（{line.text()}）")
        for part, area, full in r["areas"]:
            rep.expect(abs(area - full) < AREA_TOL,
                       f"{label}：{part}の面積が {area:.3f} mm²で、隣の面から求めた {full:.3f} mm² と合わない")
        if r["above"] > INWARD:
            rep.expect(r["kind"] == "desk", f"{label}：机まで1枚で続かず、高さ {r['low']:.2f} mm で途切れる")
        elif r["kind"] == "ridge":
            rep.expect(p.keel_z < r["low"] < p.keel_z + RIDGE, f"{label}：高さ {r['low']:.3f} mm で1点に狭まる")
        else:
            fold = r.get("fold")
            rep.expect(fold is not None and FOLD[0] <= fold.lean <= FOLD[1],
                       f"{label}：足もとの折り返しが {fold.lean if fold else 0:.2f}°（{FOLD[0]:g}〜{FOLD[1]:g}° のはず）")
            if fold:
                rep.expect(abs(r["low"] - p.keel_z) < LEVEL, f"{label}：折り目の高さが {r['low']:.3f} mm")
                rep.expect(fold.area >= MIN_AREA, f"{label}：折り返しの面積が {fold.area:.2f} mm² しかない")
