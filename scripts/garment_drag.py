"""F43e. Output pinion damping on both sewn and loose garment starts."""
from scripts import cut_checks
from scripts.grasp_trials import save


def cases():
    original=cut_checks.slow()
    for law in ("hard","slide"):
        for curve in (None,"201","301"):
            for i in cut_checks.NOMINAL:
                c=dict(original[i],friction_model=law)
                if curve:
                    c.update(output_drag=dict(curve=curve,tolerance=0))
                yield i,c


if __name__=="__main__":
    from robot import garment_path
    z=[c for i,c in cases()]
    assert len(z)==24
    for c in z[:4]:
        ref=garment_path.check(c)
        assert ref["feasible"]
        print(c["item"],ref["reach_mm"],ref["housing_gap_mm"],max(ref["speed_ratios"]))
    save("cutdrag",{},z)
