"""組み立てた状態。左右とも机の座標で、内側が +x の向きに作る（右手は使う側で反転する）。"""

from __future__ import annotations

from functools import lru_cache

from manifold3d import Manifold

from . import geom, layout as lay_mod, parts, plate as plate_mod, shell
from .layout import Layout
from .params import Params

SIDES = ("left", "right")


@lru_cache(maxsize=16)
def layout(p: Params, side: str) -> Layout:
    return lay_mod.make_layout(p, side)


@lru_cache(maxsize=16)
def plate_deck(p: Params, side: str) -> Manifold:
    return plate_mod.plate(p, layout(p, side))


@lru_cache(maxsize=16)
def base_world(p: Params, side: str) -> Manifold:
    return shell.base(p, layout(p, side))


@lru_cache(maxsize=16)
def foot_world(p: Params, side: str) -> Manifold:
    return shell.foot(p, layout(p, side))


@lru_cache(maxsize=16)
def ball_cup_world(p: Params, side: str) -> Manifold:
    rot_cup, origin = shell.ball_cup_frame(p, layout(p, side))
    return geom.move(shell.ball_cup(p, layout(p, side)), rot_cup, origin)


def half(p: Params, side: str, press: float = 0.0, knurl: bool = True, tall: float = 0.0,
         look: bool = False) -> dict[str, Manifold]:
    """片手ぶんの部品（机の座標、内側が +x）。"""
    lay = layout(p, side)

    def world(m: Manifold) -> Manifold:
        return shell.to_world(p, lay, m)

    out: dict[str, Manifold] = {
        "plate": world(plate_deck(p, side)),
        "base": base_world(p, side),
        "foot": foot_world(p, side),
    }

    caps = voice = sw_up = sw_low = sw_pins = sw_leg = stems = None
    sw_u, sw_l = parts.switch(p, tall)
    mirror = side == "right"
    sw_p = geom.union_all(parts.legs(p, q, mirror)[0] for q in parts.QUARTERS)
    sw_g = geom.union_all(parts.legs(p, q, mirror)[1] for q in parts.QUARTERS)
    stem = parts.stem(p, press)
    for key in lay.keys:
        cap = parts.place_on_key(p, key, parts.keycap_look(p, key) if look else parts.keycap(p, key), press)
        if key.kind == "voice":
            voice = cap
        else:
            caps = cap if caps is None else caps + cap
        a, b = parts.place_on_key(p, key, sw_u), parts.place_on_key(p, key, sw_l)
        c = parts.place_on_key(p, key, stem)
        d, e = parts.place_on_key(p, key, sw_p), parts.place_on_key(p, key, sw_g)
        sw_up = a if sw_up is None else sw_up + a
        sw_low = b if sw_low is None else sw_low + b
        sw_pins = d if sw_pins is None else sw_pins + d
        sw_leg = e if sw_leg is None else sw_leg + e
        stems = c if stems is None else stems + c
    out["caps"] = world(caps)
    if voice is not None:
        out["voice_cap"] = world(voice)
    bore = None
    for key in lay.keys:
        hole = parts.place_on_key(p, key, parts.stem(p).translate((0, 0, -3.0)))
        bore = hole if bore is None else bore + hole
    out["switch_upper"] = world(sw_up - bore)
    out["switch_lower"] = world(sw_low)
    out["switch_pins"] = world(sw_pins)
    out["switch_leg"] = world(sw_leg)
    out["stems"] = world(stems)
    if lay.wheel is not None:
        out["wheel"] = world(parts.wheel_in_place(p, lay, knurl))
        out["axle"] = world(parts.axle_in_place(p, lay))
    if lay.has_side_ball:
        rot_cup, origin = shell.ball_cup_frame(p, lay)
        out["ball_cup"] = ball_cup_world(p, side)
        out["ball"] = geom.move(parts.ball_in_cup(p), rot_cup, origin)
        from . import fixtures
        out["main_pcb"] = world(fixtures.main_board(p, lay))
        out["ball_pcb"] = fixtures.sensor_world(p, fixtures.sensor_print(p))
        from . import fasteners
        pins = fasteners.repeated(fasteners.shaft(p.dowel_d, -1.4, 2.6), p.optical_locators)
        out["optical_dowels"] = fixtures.optical_world(p, geom.move(pins, *fasteners.optical_mount(p)))
        out["sensor_chip"] = fixtures.package_world(p, fixtures.package_print(p))
        out["sockets"] = fixtures.socket_envelopes(p, lay)
    if side == "left":
        from . import fixtures, left_corner
        out.update(left_corner.corner_items(p, lay, press, tall))
        out["main_pcb"] = world(fixtures.main_board(p, lay))
        out["sockets"] = fixtures.socket_envelopes(p, lay)
    from . import fasteners
    out["battery"], out["rear_pcb"] = fixtures.accessory_gauges(p, lay)
    out["dowels"] = world(fasteners.repeated(fasteners.shaft(p.dowel_d, -1.4, 2.6),
                                              p.plate_locators, -p.seat_t))
    return out
