"""Insertion order and nominal clear cylinders. The motor clamps are still open."""
from .parts import (BOLTS,CLAMP,FASTEN,TOOTH,MOUNTS,AXIS,STROKE,assembly,cylinder,
                    y_bore,z_bore,shift,mirror)
from .inspect_fit import EPS,overlap


def test():
    motions=[]
    parts={p.name:p.body for p in assembly(0.,0.,False)}
    def test(name,bit,present):
        volumes=[(k,overlap(parts[k],bit)) for k in present]
        collisions={k:round(v,6) for k,v in volumes if v>EPS}
        if collisions:
            raise ValueError(f"Access {name} blocked by {collisions}")
        motions.append(dict(action=name,against=len(volumes)))
    # Before the two halves go together, face the unladen driver and
    # insert four screws from +X. The center retains the servo horn.
    present=["jaw_servo","drive_plate","output_horn"]+[f"drive_pin_{i}" for i in range(4)]
    for y,z in ((7.,0.),(-7.,0.),(0.,7.),(0.,-7.),(0.,0.)):
        test(f"input {y} {z}",cylinder(88.7,150.,2.8,AXIS+y,z),present)

    # Mount cartridge and spider before the rails. The ear heads need
    # to be recessed as the rail flange obstructs one head per end.
    parts={p.name:p.body for p in assembly(STROKE,0.,False)}
    present=["yoke","spine","axle"]
    for y in (-71.,71.):
        for z in (-4.,4.):
            test(f"spine {y} {z}",cylinder(105.25,160.,2.95,y,z),present)
    rails=[f"{i}_rail" for i in (0,1)]
    for i,sign in enumerate((1,-1)):
        for y,z in MOUNTS:
            test(f"rail {i} {y}",mirror(cylinder(111.4,160.,2.95,y,z),sign),present+rails)
    bodies=present+rails+[f"{i}_{name}" for name in ("block","rack","stem") for i in (0,1)]
    for i,sign in enumerate((1,-1)):
        def place(obj):
            return mirror(shift(obj,STROKE),sign)
        for y,z in FASTEN:
            test(f"block {i} {y} {z}",place(cylinder(CLAMP,180.,2.8,y,z)),bodies)
        for y in BOLTS:
            test(f"rack {i} {y}",place(z_bore(TOOTH,y,-65.,2.5,40.8)),bodies)
        # Only a short bit fits across the aperture. The sleeve is
        # screwed from inside before adding the silicone face.
        for z in (-11.,11.):
            bit=place(y_bore(130.,-55.,z,2.8,57.))
            test(f"sleeve {i} {z}",bit,bodies+["0_core","1_core"])
    return motions
