import numpy as np
import shapely as sh
from shapely.affinity import translate
from shapely.geometry import Point

from iris import Q, strip
from make import OUT
from motion import shp
from mount import fixed
from shape_base import W, a, turn, x, y


def scanxy(side, grow, wear):
    st, fr, tr, c, p = fixed(side)
    body = shp(c.slice(1.34)).simplify(0.0004).buffer(grow)
    post = (shp(c.slice(0.39)) & strip(29, 34, -4, 4)).simplify(0.0001).buffer(grow - wear)
    frame = shp(fr.slice(1.53)).simplify(0.0002).buffer(grow)
    notch = Q.buffer(-grow + wear)
    window = W.buffer(-grow)
    play = 0.36 - 2 * grow + wear
    print(
        side,
        grow,
        wear,
        "r",
        play,
        "min radial step",
        32.25 + grow - wear - play - (30.8 - grow + wear),
    )
    # transverse offset in the fixed coordinate frame. Same eccentricity on return.
    dirs = np.radians(np.arange(0, 360, 10))
    offsets = np.vstack(
        [
            np.zeros((1, 2)),
            *[r * np.c_[np.cos(dirs), np.sin(dirs)] for r in [(play - 0.005) * 0.5, play - 0.005]],
        ]
    )
    # prepare obstacles once in fixed coordinates. Account for additional shaft wear in the bore
    frame = (frame - Point(x, y).buffer(2.7)) | Point(x, y).buffer(2.5 + grow - wear, quad_segs=50)
    obs = sh.empty(len(offsets), geom_type=sh.GeometryType.POLYGON)
    for j, (dx, dy) in enumerate(offsets):
        obs[j] = translate(frame, -dx, -dy)
    slot = np.array([translate(notch, -dx, -dy) for dx, dy in offsets])
    win = np.array([translate(window, -dx, -dy) for dx, dy in offsets])
    for item in [obs, slot, win]:
        sh.prepare(item)
    print("side exit", min((translate(turn(post, a / 2), *d) - notch).area for d in offsets))
    for home, sign in [(0, 1), (a, -1)]:
        result = []
        for dq in np.arange(-2, 3.12, 0.04):
            t = home + sign * dq
            q = turn(body, t)
            to = turn(post, t)
            hard = ~sh.intersects(obs, q)
            fits = sh.contains(slot, to)
            if not hard.any():
                continue
            for j in np.flatnonzero(hard):
                exposure = 0 if not fits[j] else (win[j] - q).area if home == 0 else (win[j] & q).area
                result.append([j, t, dq, *offsets[j], int(fits[j]), exposure])
        vv = np.asarray(result)
        if not len(vv):
            print("no fit")
            continue
        ends = np.array([vv[vv[:, 0] == j][0] for j in np.unique(vv[:, 0])])
        catch = vv[vv[:, 5] > 0]
        np.savetxt(
            OUT / f"{side}-xy-{grow}-{wear}-{home}.csv",
            vv,
            delimiter=",",
            header="id,t,deg,dx,dy,fits,window_err",
        )
        print(
            home,
            "hard offsets",
            len(ends),
            "lands on top at stop",
            len(ends) - sum(ends[:, 5]),
            "first blocked",
            next((v for v in ends if v[5] == 0), None),
        )
        if len(catch):
            print(
                "caught",
                len(np.unique(catch[:, 0])),
                np.round([min(catch[:, 2]), max(catch[:, 2])], 4),
                "window err",
                catch[np.argmax(catch[:, 6])],
                "worst start",
                max([r[-1] for r in catch if abs(r[2]) < 1e-5], default=None),
            )
            worst = catch[catch[:, 6].argmax()]
            j = int(worst[0])
            q = turn(body, worst[1])
            print("bounds", (win[j] - q if home == 0 else win[j] & q).bounds)
        else:
            print("zero catch")


if __name__ == "__main__":
    for side in ["left", "right"]:
        for g, w in [(0, 0), (-0.15, 0.05), (0.15, 0)]:
            scanxy(side, g, w)
