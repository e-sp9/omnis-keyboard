"""キー面の上の配置。キー面の座標 (u, v) で、左右とも内側を +u として決める。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from manifold3d import CrossSection

from . import geom
from .params import Params

CRADLE = 1.6   # 軸受けの溝が窓の端から伸びる長さ


@dataclass(frozen=True)
class Key:
    name: str
    kind: str            # "alpha" | "thumb" | "voice"
    u: float
    v: float
    rot: float = 0.0
    cap_w: float = 16.5
    cap_d: float = 16.5
    sink: float = 0.0    # スイッチが載る面をどれだけ下げるか
    turn: float = 0.0    # キャップはそのままで、スイッチ本体（とソケット）だけを回す角度。左手のコーナーで使う

    def cap_poly(self, grow: float = 0.0) -> np.ndarray:
        return geom.rect_corners(self.u, self.v, self.cap_w + 2 * grow, self.cap_d + 2 * grow, self.rot)

    def cap_section(self, grow: float = 0.0) -> CrossSection:
        return geom.rect(self.u, self.v, self.cap_w + 2 * grow, self.cap_d + 2 * grow, self.rot)

    def square(self, size: float) -> CrossSection:
        return geom.rect(self.u, self.v, size, size, self.rot)


@dataclass(frozen=True)
class Layout:
    side: str                       # "left" | "right"
    keys: tuple[Key, ...]
    u_out: float
    u_in: float
    v_front: float
    v_back: float
    outline: tuple[tuple[float, float], ...]   # 上面の輪郭。反時計回り
    has_side_ball: bool                        # 右手：手前内側の角のコーナーファセットにトラックボールを埋め込む
    wheel: tuple[float, float, float, float] | None   # 窓 (u0, u1, v0, v1)。左だけ
    lip: tuple[float, float, float, float] | None     # 仕切り (u0, u1, v0, v1)。付けるときだけ

    has_corner: bool = True  # The upper shell, foot and retention interface share this facet.

    def key(self, name: str) -> Key:
        for k in self.keys:
            if k.name == name:
                return k
        raise KeyError(name)

    @property
    def alphas(self) -> tuple[Key, ...]:
        return tuple(k for k in self.keys if k.kind == "alpha")

    @property
    def thumbs(self) -> tuple[Key, ...]:
        return tuple(k for k in self.keys if k.kind == "thumb")


def _alpha_keys(p: Params) -> list[Key]:
    keys = []
    columns = zip(p.stagger, p.row_pitch, p.column_offset, strict=True)
    for col, (shift, pitch, du) in enumerate(columns):
        u = p.pitch * col + du
        home = p.pitch + shift
        for row in range(p.rows):
            keys.append(Key(f"c{col}r{row}", "alpha", u, home + pitch * (row - 1),
                            cap_w=p.cap, cap_d=p.cap))
    return keys


def former_voice_seat(p: Params, alphas: list[Key]) -> Key:
    """Fixed datum for the common deck height, independent of the corner controls."""
    v = alphas[0].v - p.cap / 2.0 - 1.2 - 7.0
    return Key("voice", "voice", -1.25, round(v, 2), cap_w=14., cap_d=14., sink=1.8)


def wheel_axis_w(p: Params) -> float:
    return p.top + p.wheel_rise - p.wheel_d / 2.0


def wheel_flat_w(p: Params) -> float:
    return wheel_axis_w(p) - (p.wheel_d / 2.0 - p.wheel_end) - 0.25


def make_layout(p: Params, side: str) -> Layout:
    if side not in ("left", "right"):
        raise ValueError(side)
    alphas = _alpha_keys(p)
    u_out = -p.cap / 2.0 - p.margin_outer
    u_in = p.pitch * (len(p.stagger) - 1) + p.cap / 2.0 + p.margin_inner
    v_back = max(k.v for k in alphas) + p.cap / 2.0 + p.well_gap + p.rim
    keys: list[Key] = list(alphas)
    wheel = lip = None

    # 親指キーは左右とも同じキー面の座標に置く。主親指キーは右が Enter、左が Space。
    w1 = p.enter_w * p.pitch - (p.pitch - p.cap)
    main = "enter" if side == "right" else "space"
    keys += [Key(main, "thumb", *p.enter_at, p.enter_rot, cap_w=w1, cap_d=p.cap),
             Key("thumb2", "thumb", *p.thumb2_at, p.thumb2_rot, cap_w=p.cap, cap_d=p.cap),
             Key("thumb3", "thumb", *p.thumb3_at, p.thumb3_rot, cap_w=p.cap, cap_d=p.cap)]

    outline = (
        (u_out, p.v_front),
        (u_in, p.v_front),
        (u_in, v_back),
        (u_out + p.back_cut_u, v_back),
        (u_out, v_back - p.back_cut_v),
    )
    return Layout(side, tuple(keys), u_out, u_in, p.v_front, v_back, outline,
                  has_side_ball=(side == "right"), wheel=wheel, lip=lip)


# ---- くぼみ --------------------------------------------------------------------

def well_gap(p: Params, key: Key) -> float:
    """キャップとくぼみの壁の片側のすき間。1u より幅の広い主親指キーだけ広げる。"""
    return p.wide_well_gap if key.cap_w > p.cap + 1e-9 else p.well_gap


def well_rects(p: Params, lay: Layout) -> list[tuple[float, float, float, float, float]]:
    return [(k.u, k.v, k.cap_w + 2 * well_gap(p, k), k.cap_d + 2 * well_gap(p, k), k.rot)
            for k in lay.keys if k.kind != "voice"]


def wells(p: Params, lay: Layout) -> CrossSection:
    return geom.union_all([geom.rect(*r) for r in well_rects(p, lay)])


def flange_wells(p: Params, lay: Layout) -> CrossSection:
    size = p.sw_flange + 2 * p.flange_gap
    return geom.union_all([k.square(size) for k in lay.keys if k.kind != "voice"])


def voice_well(p: Params, lay: Layout) -> CrossSection | None:
    for k in lay.keys:
        if k.kind == "voice":
            return k.square(p.sw_flange + 2 * p.flange_gap)
    return None
