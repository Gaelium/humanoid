"""The shapes of the printed hands, for the eye: every part of hardware/hand/cad.py where it sits in the closed hand, as STL files in work/films/sim/parts.

The simulation knows a hand as a few boxes. A film may draw the parts that will be printed in their place (film/look.py), and bought parts (servo, rods, bearings,
screws, metal plate) as cad.py draws them. Needs the CAD Python (CadQuery 2.6.1), like hardware/hand/export.py, and writes nothing into the repo:

  cd <worktree>
  PYTHONDONTWRITEBYTECODE=1 PYTHONPATH= /path/to/cad/python -B -m film.parts

The numbers of the parts and the code that shapes them go into parts.json. film/look.py draws them only while they are those of hardware/hand/manifest.json.
"""
import hashlib
import json
import struct

from . import SIM, safe

TOLERANCE, ANGLE = .05, .25         # mm and radians, how far a flat triangle may lie off a round surface
LEFT_OUT = "gears", "plug"          # room kept free for things that are not designed yet
KINDS = dict(servo="servo", rod="steel", bearing="steel", screw="steel", plate="steel")


def group(label, part, material):
    """-> (the body that carries it, what it looks like)"""
    head = label.split(".")[0] if "." in label else "frame"
    if head in "lr" and (label.split(".")[1] in ("toe", "cap") or label.split(".")[1].startswith("toescrew")):
        head += "tip"
    return ("pinion" if part == "pinion" else head), KINDS.get(part) or material


def stl(triangles):
    """A binary STL file. triangles: rows of three corners"""
    out = [b"\0" * 80, struct.pack("<I", len(triangles))]
    for corners in triangles:
        out.append(struct.pack("<12fH", 0., 0., 0., *(x for p in corners for x in p), 0))
    return b"".join(out)


def main():
    from hardware.hand import cad, export, params as P
    folder = safe(SIM / "parts")
    folder.mkdir(parents=True, exist_ok=True)
    said = dict(format="film-parts/1", params_sha256=P.sha(), source_sha256=export.source_sha(), hands={})
    for hand in P.HANDS:
        groups = {}
        for label, part, item in cad.placed(hand):
            if part in LEFT_OUT:
                continue
            points, faces = item.tessellate(TOLERANCE, ANGLE)
            points = [p.toTuple() for p in points]
            groups.setdefault(group(label, part, cad.PARTS[part][0] if part in cad.PARTS else ""), []).extend([points[k] for k in f] for f in faces)
        said["hands"][hand] = {}
        for (body, look), triangles in sorted(groups.items()):
            data, name = stl(triangles), f"{hand}-{body}-{look}.stl"
            safe(folder / name).write_bytes(data)
            said["hands"][hand][name] = dict(body=body, look=look, triangles=len(triangles), sha256=hashlib.sha256(data).hexdigest())
            print(name, len(triangles))
    safe(folder / "parts.json").write_text(json.dumps(said, indent=1) + "\n")


if __name__ == "__main__":
    main()
