"""Export the unpowered, untested height screen to a fresh local directory."""
import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq

from hardware.cad.stl_check import validate
from .coupon import HEAD, FOOT, PUCKS, RAMP, SITES, template


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def body(puck):
    """Build upside down, broad optical datum against the print bed."""
    def square(span, z):
        h = span/2.
        return cq.Wire.makePolygon([(-h, -h, z), (h, -h, z), (h, h, z), (-h, h, z)],
                                   close=True)

    levels = [(HEAD, 0.), (HEAD, puck.cap_mm), (FOOT, puck.cap_mm+RAMP), (FOOT, puck.height)]
    return cq.Solid.makeLoft([square(w, z) for w, z in levels], ruled=True)


def verify(part, puck):
    if not part.isValid() or len(part.Solids()) != 1 or abs(part.Volume()-puck.volume) > 1e-4:
        raise ValueError("Solid or volume check failed")
    for z, span in ((0., HEAD), (puck.height, FOOT)):
        caps = [f for f in part.Faces() if abs(f.Center().z-z) < 1e-6]
        if len(caps) != 1 or abs(caps[0].Area()-span**2) > 1e-5:
            raise ValueError("Unexpected datum or contact area")


def generate(folder):
    folder.mkdir(parents=True, exist_ok=False)
    spec = {"cadquery": cq.__version__, "units": "mm", "parts": {},
            "source_sha256": {p.name: digest(p) for p in
                              (Path(__file__), Path(__file__).with_name("coupon.py"))}}
    for name, puck in PUCKS.items():
        part = body(puck)
        verify(part, puck)
        step, stl = folder/f"{name}.step", folder/f"{name}.stl"
        part.exportStep(str(step))
        verify(cq.importers.importStep(str(step)).val(), puck)
        if not part.exportStl(str(stl), relative=False, parallel=False):
            raise RuntimeError("STL export failed")
        bounds = [[-HEAD/2, -HEAD/2, 0.], [HEAD/2, HEAD/2, puck.height]]
        stats = validate(stl, puck.volume, bounds)
        if stats["euler"] != 2:
            raise ValueError("Unexpected topology")
        spec["parts"][name] = dict(
            height_mm=puck.height, nominal_solid_g=puck.mass, nominal_load_mN=puck.reference_load,
            contact_area_mm2=FOOT**2, step_reimport=True, mesh=stats, stl_sha256=digest(stl),
        )
    for site in SITES:
        template(site, folder/f"readings_{site}mm.csv")
    with (folder/"checks.json").open("x") as f:
        json.dump(spec, f, indent=2)
        f.write("\n")
    files = sorted(folder.iterdir())
    with (folder/"SHA256SUMS").open("x") as f:
        for path in files:
            f.write(f"{digest(path)}  {path.name}\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path(".local/cxcloth/height_screen"))
    args = ap.parse_args()
    generate(args.out)


if __name__ == "__main__":
    main()
