"""左モジュール上部のかんぬき固定。窓の座標（x 手前、y 上、z 奥）で書く。

八角枠（04b）の上辺から奥へ舌を1本伸ばし、モジュール裏のブリッジに載せたかんぬきを舌の窓へ差し込む。
音声キーを押した力は、モジュール → 基板押さえのネジ → ブリッジ → かんぬき → 舌 → 八角枠の
重なり代 → アッパーケース前面、の順に流れる。アッパーケースは既存の形のまま使う。
"""

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g

# 舌（八角枠と一体）。上端は窓の屋根、下端は04Lの上縁（外形+0.20 mm）から離す。
TONGUE_Y = (32.00, 33.55)
TONGUE_SIDE = .30          # 窓の切妻との片側すき間
LEDGE_Y = 31.75            # モジュール側に残す縁。キャップの窪みとの間を2本の線（0.8 mm）で刷る
WINDOW_BASE = 13.60
DEPTH = 3.90
BORE = 2.40
SLOT = 2.50
REAR = 14.40               # ブリッジの裏面＝かんぬきの滑り面
PLATE_LOW = 9.60           # ソケット上面 8.90 から 0.70 離す
BOSS_TOP = 12.20           # 04Lを留めるボスの上面。M2x5 の掴み 2.20 を保つ
NOSE_W = 2.60              # かんぬき先端の半幅
NOSE_SIDE = 1.20           # 先端の垂直な側面の高さ
ROOF = 1.30                # 窓の屋根の勾配（水平から 52.4°）。0.20 mm 積層で支持率 60% 以上
TAPER = .14                # かんぬき 1 mm の差し込みで先端が上がる量（8.0°、自己保持）
KEY_BOLT = (0., 22.60)
KEY_GRIP = 3.40            # M2x6
STEP = .09                 # 0.20 mm 積層の屋根は段の角で先に当たる。その分だけ先端を下げる（G-codeの実測）
TRAVEL = (-3.60, 2.00)     # 引き込み、締め代の余り
TIP_Y = 35.20              # 設計位置での先端
SEAT_RELIEF = .20          # 八角枠の上部だけ、窓の内側を1層下げて重なり代を先に着座させる


def _window():
    from .params import DEFAULT as p
    from . import parts
    return parts.ball_arch_section(p)


def tongue_section(grow=0.):
    """舌の断面（XY）。窓の輪郭に沿う台形。"""
    strip = g.rect(0, sum(TONGUE_Y) / 2, 40, TONGUE_Y[1] - TONGUE_Y[0])
    cs = g.grow(_window(), -TONGUE_SIDE) ^ strip
    return g.grow(cs, grow) if grow else cs


def wedge(y, half, low, side, lift=0.):
    """かんぬき先端の断面（XZ、五角形）を y の位置に置いた点列。lift はテーパー分の上がり。"""
    top = low + side + lift
    return [(-half, y, low), (half, y, low), (half, y, top), (0, y, top + half * ROOF), (-half, y, top)]


def _loft(a, b):
    return Manifold.hull_points(np.asarray(a + b, float))


def nose_lift(y):
    """設計位置での先端の高さの補正。奥（+y）へ向かって低くなる。舌の中央で 0。"""
    return -TAPER * (y - sum(TONGUE_Y) / 2)


def nose(y, half=NOSE_W, side=NOSE_SIDE, drop=0.):
    # Keep the original tongue datum. Taper the underside only beyond the backing plate.
    low = max(WINDOW_BASE, REAR - .65 * max(0., y - 31.0))
    return wedge(y, half, low, side + WINDOW_BASE - low, nose_lift(y) - STEP - drop)


def window(clear=0.):
    """舌の窓。屋根はかんぬきと同じテーパー。側面と床は逃がす。"""
    y0, y1 = TONGUE_Y[0] - .5, TONGUE_Y[1] + .5
    half = NOSE_W + .25
    # 側面を広げても屋根の面はかんぬきと同じ平面に載せる。
    side = NOSE_SIDE - .25 * ROOF + clear
    low = WINDOW_BASE - .45
    return _loft(wedge(y0, half, low, side + .45, nose_lift(y0)), wedge(y1, half, low, side + .45, nose_lift(y1)))


def tongue():
    """八角枠の裏（z = 0）から立つ舌。"""
    cs = tongue_section()
    apex = WINDOW_BASE + NOSE_SIDE + NOSE_W * ROOF + abs(nose_lift(TONGUE_Y[0]))
    top = apex + 1.60
    body = g.prism(cs, -.05, top)
    # 上は屋根と平行な切妻に落とし、メイン基板とキャップの側から離す。
    y0, y1 = TONGUE_Y[0] - 1, TONGUE_Y[1] + 1
    flat = .9
    w = 9.
    shoulder = top - (w - flat) * ROOF
    prof = [(-w, -1), (w, -1), (w, shoulder), (flat, top), (-flat, top), (-w, shoulder)]
    body ^= Manifold.hull_points(np.array([(x, y, z) for y in (y0, y1) for x, z in prof], float))
    return body - window()


def frame_relief():
    """八角枠の裏面（z = 0）を上部だけ1層下げる。窓の外の重なり代は残す。"""
    area = g.grow(_window(), -.02) ^ g.rect(0, 40, 80, 2 * (40 - 14.2))
    keep = g.grow(tongue_section(), .60)
    return g.prism(area - keep, -SEAT_RELIEF, .5)


def module_cut(p):
    """モジュールの上辺を舌の通り道として開ける。SK3の爪座は LEDGE_Y まで残す。"""
    cut = g.box(-20, 20, LEDGE_Y, 40, -1, 40)
    # 04Lが薄い側（1.44 mm）でかんぬきが 0.16 mm 前に出ても、縁の上を通れる高さにする。
    return cut + g.box(-4.4, 4.4, 29, 40, 13.00, 40)


def pads():
    """04Lの裏に当てる3か所。SK3のパッド（上端 y=27.14）、脚の穴、ビア、配線を避ける。"""
    centre = g.rect(-.4, 29.0, 7.6, 2.5)
    sides = g.rect(10.3, 22.9, 2.4, 3.4) + g.rect(-10.3, 22.9, 2.4, 3.4)
    return centre + sides


def bridge(p):
    """基板押さえ2個を一体にした背当て板。裏面を下にして刷る。"""
    from . import fasteners as fs
    from .left_corner import board_outline

    ring = g.union_all(fs.disc(q, 10.4) for q in p.corner_screws)
    # エンコーダー押さえ（y <= 12.96、x + y <= -2.84）の上をまっすぐ奥へ抜ける形にする。
    far = 60
    above = g.rect(0, 13.35 + far, 200, 2 * far)
    for s in (-1, 1):
        n, t = np.array([s, 1.]) / np.sqrt(2), np.array([1., -s]) / np.sqrt(2)
        q = n * -1.72
        above ^= g.section([q - t * 90, q + t * 90, q + t * 90 + n * 90, q - t * 90 + n * 90])
    feet = ring ^ above
    top = g.section([(-6.6, 25.2), (6.6, 25.2), (6.6, 29.0), (5.2, 30.95), (-5.2, 30.95), (-6.6, 29.0)])
    web = CrossSection.batch_hull([feet, top]) - g.rect(0, 10, 16.4, 10.8)
    room = g.grow(board_outline(p), .12 - .35)
    body = g.prism(web ^ room, PLATE_LOW, REAR)
    seat = p.corner_datum + p.pcb_t
    body += g.prism((feet + (pads() ^ g.grow(board_outline(p), -.30))) ^ room, seat, PLATE_LOW + .05)
    for q in p.corner_screws:
        body -= fs.shaft(6.8, p.corner_datum, BOSS_TOP + .48, q)
        body -= fs.shaft(BORE, 5, 20, q)
    body += fs.shaft(6.4, 9.20, PLATE_LOW + .1, KEY_BOLT)
    body -= fs.pilot(p, DEPTH).translate((*KEY_BOLT, REAR))
    return g.weld(body)


def key(p):
    """かんぬき。下端のつまみを造形面に置き、y を上にして刷る。先端の斜面が積層段差にならない。"""
    x, yb = KEY_BOLT
    base = REAR
    tail = tail_y() + 2.6   # 長穴の下に 1.9 mm 残す
    y0 = tail - 2.6
    body = g.box(-3.9, 3.9, tail - .1, 29.8, base, base + KEY_GRIP)
    # つまみ。押し上げる段と造形時の足を兼ねる。
    body += g.box(-5.0, 5.0, y0, y0 + 1.6, base, base + 5.6)
    body += _loft([(sx * 5.0, y0 + 1.55, z) for sx in (-1, 1) for z in (base, base + 5.6)],
                  [(sx * 3.9, y0 + 4.2, z) for sx in (-1, 1) for z in (base, base + KEY_GRIP)])
    ys = (28.2, 29.8, TIP_Y)
    # 根元は板から 45° 以内で立ち上がる。
    rise = _loft([(sx * 3.0, ys[0] - 1.6, z) for sx in (-1, 1) for z in (base, base + KEY_GRIP)],
                 nose(ys[1]))
    body += rise + _loft(nose(ys[1] - .02), nose(31.0)) + _loft(nose(31.0), nose(ys[2]))
    # 先端の食いつき。
    lead = Manifold.hull_points(np.array(
        [(sx * 5, TIP_Y + dy, z) for sx in (-1, 1) for dy, z in
         ((-.8, base - 1), (-.8, base + 9), (1, base - 1), (1, base + 9))], float))
    tip = _loft(nose(TIP_Y - .8),
                nose(TIP_Y, NOSE_W - .5, NOSE_SIDE - .4, .3))
    body = (body - lead) + tip
    r = SLOT / 2
    a, b = yb - TRAVEL[1], yb - TRAVEL[0]
    slot = CrossSection.batch_hull([CrossSection.circle(r, 48).translate((x, y)) for y in (a, b)])
    slot += g.section([(x - r / np.sqrt(2), b + r / np.sqrt(2)), (x + r / np.sqrt(2), b + r / np.sqrt(2)), (x, b + r * 1.63)])
    body -= g.prism(slot, base - 1, base + 10)
    # ネジの頭と六角レンチの通り道。
    head = CrossSection.batch_hull([CrossSection.circle(2.15, 48).translate((x, y)) for y in (a, b)])
    head += g.section([(x - 1.52, b + 1.52), (x + 1.52, b + 1.52), (x, b + 3.04)])
    body -= g.prism(head, base + KEY_GRIP, base + 10)
    return g.weld(body.trim_by_plane((0, 0, 1), base))


def key_print(p, shape=None):
    """y を上へ。つまみの端面が造形面。"""
    m = key(p) if shape is None else shape
    m = m.rotate((90, 0, 0))
    b = m.bounding_box()
    return m.translate((0, -(b[1] + b[4]) / 2, -b[2]))


def bridge_print(p, shape=None):
    m = bridge(p) if shape is None else shape
    return m.mirror((0, 0, 1)).mirror((1, 0, 0)).translate((0, -20, REAR))


def in_place(bridge_stl, latch_stl):
    return dict(corner_bridge=bridge_stl.rotate((0, 180, 0)).translate((0, 20, REAR)),
                corner_latch=latch_stl.rotate((-90, 0, 0)).translate((0, tail_y(), REAR + 2.8)))


def tail_y():
    return KEY_BOLT[1] - TRAVEL[1] - SLOT / 2 - 1.9 - 2.6


def inspect(rep, p, module, frame, corner_bridge, corner_latch):
    """Gauge full bearing surfaces and the complete opening stroke in the assembled STL."""
    from . import fasteners as fs, rear_checks
    from .roof_audit import require

    def compare(label, sample, reference):
        missing = abs((reference - sample).volume())
        extra = abs((sample - reference).volume())
        require(max(missing, extra) < .0005, f"{label} 欠損 {missing:.5f}、余分 {extra:.5f} mm³")

    rear = g.box(-40, 40, LEDGE_Y, 40, .01, 40)
    compare("上部の舌と窓", frame ^ rear, tongue() ^ rear)
    compare("背当て板と圧入穴", corner_bridge, bridge(p))
    compare("かんぬきと長穴", corner_latch, key(p))
    for x, y in p.corner_screws:
        bore = fs.shaft(2.38, BOSS_TOP, REAR, (x, y))
        require(abs((bore ^ corner_bridge).volume()) < .0005, "背当て板のM2通し穴")
    bolt = fs.shaft(2.20, REAR, REAR + KEY_GRIP, KEY_BOLT)
    bolt += fs.shaft(fs.HEAD_D, REAR + KEY_GRIP, REAR + KEY_GRIP + 2, KEY_BOLT)
    sweep = rear_checks.travel(bolt, 1, -TRAVEL[1], -TRAVEL[0])
    require(abs((sweep ^ corner_latch).volume()) < .0005, "M2の移動経路")
    for dz in (-.16, 0., .16):
        dy = (STEP - dz) / TAPER
        require(TRAVEL[0] < dy < TRAVEL[1], "かんぬきの調整範囲")
        plate = corner_bridge.translate((0, 0, dz))
        slider = corner_latch.translate((0, 0, dz))
        # The slide is parallel to the rear plane over the complete stroke.
        # Bound that face analytically, since travel() pads all cross axes.
        require(abs(slider.bounding_box()[2] - plate.bounding_box()[5]) < 1e-5,
                "かんぬきと背当て板の摺動面")
        path = rear_checks.travel(slider, 1, TRAVEL[0], dy)
        require(abs((plate ^ module).volume()) < .0005, "背当て板のボス逃げ")
        require(abs((path ^ (module + frame)).volume()) < .0005, "かんぬきの摺動")
        # Both roof flanks must bear across the tongue. A point or edge contact fails.
        contact = slider.translate((0, dy, .01)) ^ frame
        for side in (-1, 1):
            area = abs(contact.trim_by_plane((side, 0, 0), 0).volume()) / .01
            require(area > 2., "かんぬきの面接触")
    a, b = np.asarray(p.corner_locators)
    pitch = np.linalg.norm(b - a)
    axis = (b - a) / pitch
    pins = module ^ fs.repeated(fs.shaft(1.9, p.corner_datum, p.corner_datum + 1.5), (a, b))
    for error in (-.1, .1):
        holes = fs.repeated(fs.shaft(1.45, 0, 10), (a - axis * error / 2, b + axis * error / 2))
        require(abs((pins - holes).volume()) < .0005, "04Lの2穴同時挿入")
    area = pins.slice(p.corner_datum + .01).area()
    rep.add(f"- 04Lピン間隔 {pitch:.3f} mm。直径1.45 mm、ピッチ±0.10 mmで同時挿入の干渉0.000 mm³。"
            f"根元2本の合計断面積 {area:.3f} mm²、横荷重15 Nを等分した平均せん断応力 {15/area:.2f} MPa。")
    rep.add("- 板厚1.44／1.60／1.76 mmで背当て板とかんぬきの移動経路、左右の接触面を確認。")
