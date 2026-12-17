"""Sensitivity of the pin fit, mechanical stop and tipping load. No material test implied."""

from pathlib import Path
import json

from . import analysis, door, door_checks as audit, door_fem, manifest, shell


def margins(stl, p, files):
    from check import load_manifold
    lid = door.from_print(p, load_manifold(stl / files["battery_door"])[1])
    thick = audit._fat(lid, audit.FAT)
    # Two independent Z errors and the assumed extra play after wear. A collision
    # with a seat in the closed position indicates a flushness error, not a hard jam.
    dz = 2*audit.Z_PRINT + audit.WEAR
    cell = door.cell(p, 14.5, 50.5, p.door_ribbon)
    cog = analysis.centroid(cell)[0]
    for side in ("left", "right"):
        foot = shell.foot_from_print(p, load_manifold(stl / files[side+"_foot"])[1], side)
        local = audit._local(foot, p)
        block = audit._fat(local, audit.FAT)
        blocked = []
        for bias in (-dz, dz):
            poses = [door.tilt(p, thick, deg).translate((0,0,bias)) for deg in range(0, 16)]
            poses += [door.tilt(p, thick, p.door_tilt, door.RELEASE*i/14).translate((0,0,bias))
                      for i in range(1, 15)]
            poses += [door.tilt(p, thick, p.door_tilt, door.RELEASE, i/4).translate((0,0,bias))
                      for i in range(1, 45)]
            hits = [abs((part ^ block).volume()) for part in poses]
            blocked.append({"dz": bias, "closed": hits[0], "moving": max(hits[1:])})
        stop = next(a/10 for a in range(150, 300) if (door.tilt(p,lid,a/10) ^ local).volume() > audit.ZERO)
        cell_gap = min(door.tilt(p,lid,a/10).min_gap(cell+door.ribbon(p), 3)
                       for a in range(0, round(stop*10)+1, 5))
        tipping = {}
        for mass in (0., 23., 31.):
            state = analysis.stability(p, side, "centres", "box", extra=(mass,cog))
            tipping[mass] = min(state.tip_force.values())
        yield {"side": side, "pin_bias_mm3": blocked, "stop_degrees": stop,
               "unloaded_cell_gap_to_stop": cell_gap, "tip_N_by_added_grams": tipping}
    for pitch in (.60, .53):
        summary = door_fem.press(p, model=door_fem.lid_model(p, pitch))
        yield {"pitch": pitch, "FEM":summary}


if __name__ == "__main__":
    stl = Path(__file__).resolve().parents[1]/"stl"
    _, params, names = manifest.load_intact_set(stl, None, None)
    for record in margins(stl, params, names):
        print(json.dumps(record, ensure_ascii=False))
