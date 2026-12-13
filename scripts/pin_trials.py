"""Transfer the actual radial pins and coils to a native stop."""
from scripts.challenges import store
from scripts.release_return import stops
from robot.pin_law import FITS

VARIANTS=((None,False),)+tuple((fit,inverse) for inverse in (False,True) for fit in FITS)


def cases():
    original=list(stops())[:16]
    assert {c["shift_um"] for c in original}=={0}
    for fit,inverse in VARIANTS:
        for i,c in enumerate(original):
            for pulse in (c["pulse"],1.07 if c["pulse"]==2.3 else 31.5):
                d=c["series"] if not fit else dict(c["series"],cartridge=fit,pin_inverse=inverse)
                yield dict(c,series=d,pulse=pulse,reference=i)


if __name__=="__main__":
    items=list(cases())
    assert len(items)==416
    store("pinbench",dict(runtime="accelerated",cpu_rigid=True,
        common=dict(model="pin_bench",task="shaft",design="packed155",device="cpu",
                    backend="Native MuJoCo"),cases=items))
