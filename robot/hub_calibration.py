"""F39b. Interpolate a symmetric loading/unloading calibration on each cartridge."""
from .hub_cell import (Cell,combinations,STOPS,TOL,extension,ORIGIN,
                       layout,np,digest,canonical)

KNOTS=(.8,1.6,2.7,3.1,6.,14.,24.,30.,32.)
ERRORS=(0.,.0125,.025,.05)
LOAD=.1
TRAVEL=.015


def pair(cell,load):
    # Adjacent rows are the two friction senses of one assembly.
    signs=cell.variation
    assert np.all(signs[::2,:6]==signs[1::2,:6]) and np.all(signs[::2,6]==-signs[1::2,6])
    x=cell.inverse(load)
    return np.repeat(x.reshape(-1,2).mean(axis=1),2)


def measured(cell,err):
    return np.column_stack([pair(cell,v+err*LOAD)+err*TRAVEL for v in KNOTS])


def interpolate(table):
    values=[]
    for v in STOPS:
        j=np.searchsorted(KNOTS,v)
        f=(v-KNOTS[j-1])/(KNOTS[j]-KNOTS[j-1])
        values.append((1.-f)*table[:,j-1]+f*table[:,j])
    return np.column_stack(values)


def evaluate(c):
    cell=Cell(c,combinations())
    vals,issues=cell.evaluate()
    other=np.logical_or.reduce([issues[k] for k in ("stroke","coil","bind","radius","bearing")])
    lower,central,upper=[measured(cell,x) for x in (-1.,0.,1.)]
    ordered=np.min(lower[:,1:]-upper[:,:-1],axis=1)
    invalid=(ordered<=0.)|(upper[:,-1]>=3.)|(lower[:,0]<=0.)
    a,b,d=map(interpolate,(lower,central,upper))
    assert np.all(a<b) and np.all(b<d)
    base=np.tile([extension(f) for f in STOPS],(len(cell.r),1))
    floor=np.array(STOPS)*(1.-np.array(TOL))
    ceil=np.minimum(np.array(STOPS)*(1.+np.array(TOL)),36.)
    left=np.column_stack([cell.inverse(t) for t in floor])
    right=np.column_stack([cell.inverse(t) for t in ceil])
    slack=np.minimum(a-left,right-d)
    limiting=np.unravel_index(np.argmin(slack),slack.shape)

    def outcome(x,y,calibrated):
        ok=(x>=left)&(y<=right)
        passes=ok.all(axis=1)&~other
        if calibrated:
            passes&=~invalid
        lo=np.column_stack([cell.reaction(t) for t in x.T])
        hi=np.column_stack([cell.reaction(t) for t in y.T])
        assert np.all(ok==((lo>=floor)&(hi<=ceil)))
        return dict(passed=passes.sum(),met=ok.sum(axis=0),over=(hi[:,3]>36.).sum(),
                    lo_N=lo.min(axis=0),hi_N=hi.max(axis=0))

    old=outcome(base,base,False)
    assert old["passed"]==np.count_nonzero(~np.logical_or.reduce(list(issues.values())))
    trials=[outcome(a-e,d+e,True) for e in ERRORS]
    assert all(t["passed"]>=s["passed"] for t,s in zip(trials,trials[1:]))
    return dict(control=old,ideal=outcome(b,b,True),bounds=trials,spacing_mm=min(ordered),
                bad_table=invalid.sum(),bad_geometry=other.sum(),
                calibration_mm=[lower.min(axis=0),upper.max(axis=0)],
                capacity_um=1000*slack.min(axis=0),smallest_um=1000*slack.min(),
                corner=limiting[0],signs=cell.variation[limiting[0]].astype(int),
                limiting_N=STOPS[limiting[1]],corners=len(cell.r),
                outer_mm=max(vals["outer_mm"]),extension_mm=max(vals["extension_mm"]))


def solve(c,row,capture=None):
    m=evaluate(c)
    fail=[]
    if m["bad_geometry"]:
        fail.append("package")
    if m["bad_table"]:
        fail.append("calibration")
    if m["smallest_um"]<0.:
        fail.append("accuracy")
    inputs=dict(source=ORIGIN,arm=layout(c).tolist(),loads=KNOTS,errors=ERRORS,
                load_N=LOAD,travel_mm=TRAVEL,control=c["control"])
    row.update(outcome="fail" if fail else "pass",events=fail,metrics=m,
               cause="mechanical" if fail else "none",assets_sha256=digest(canonical(inputs).encode()))
