"""F26d. Field just after freeing the marker nodes with the sheet at rest."""
import numpy as np

from .initial_sheet import Elastic,prepare
from .textile import marker_indices,markers,rectangle,resample
from .ledger import digest


def field(sheet,x,ids,c):
    """Use physical area and the same lumped masses as Shell, in float64."""
    mass=c["density"]*sheet.area*sheet.mass_fraction
    if np.any(mass<=0) or x.shape!=sheet.vertices.shape or not np.isfinite(x).all():
        raise ValueError("Invalid free cloth state")
    marker=ids.ravel()
    support=ids[0,[0,-1]]
    released=np.setdiff1d(marker,support)
    free=np.setdiff1d(np.arange(len(x)),marker)
    groups=dict(driven=support,released=released,other=free)
    joined=np.concatenate(list(groups.values()))
    if (len(marker)!=len(np.unique(marker)) or min(map(len,groups.values()))==0
            or not np.array_equal(np.sort(joined),np.arange(len(x)))):
        raise ValueError("Nodes must form distinct nonempty groups")
    energy,grad=Elastic(sheet,c).value_grad(x)
    stress=sheet.strain(x)
    location=sheet.edges[abs(stress).argmax()]
    center=np.average(x,weights=mass,axis=0)
    load=-grad+mass[:,None]*[0.,0.,-9.81]
    norm=np.linalg.norm(load,axis=1)
    accel=norm/mass
    def describe(nodes):
        a=nodes[accel[nodes].argmax()]
        return dict(nodes=len(nodes),max_force_N=norm[nodes].max(),maximum_node=a,
                    max_accel_m_s2=accel[a],mass_mg=1.e6*mass[a],force_N=norm[a],
                    first_m_s=accel[a]*c["dt"],impulse_energy_uJ=.5e6*(c["dt"]**2)*(norm[nodes]@accel[nodes]),
                    min_mass_mg=1.e6*min(mass[nodes]),max_mass_mg=1.e6*max(mass[nodes]))
    stats={k:describe(v) for k,v in groups.items()}
    # The driven group's unconstrained speed is diagnostic only.
    limiting=max(("released","other"),key=lambda k:stats[k]["first_m_s"])
    near=sheet.vertices[location,None]-sheet.vertices[released]
    fx=np.linalg.norm(grad.sum(axis=0))
    tx=np.linalg.norm(np.cross(x-center,grad).sum(axis=0))
    result=dict(groups=stats,net_uN=fx*1.e6,net_uNm=tx*1.e6,
        force_energy_mJ=energy*1000.,limiting=limiting,free_speed=stats[limiting]["first_m_s"],
        strain=abs(stress).max(),signed_strain=stress[abs(stress).argmax()],strain_nodes=location,
        on_released=np.isin(location,released).sum(),on_driven=np.isin(location,support).sum(),
        near_released_mm=1000.*np.linalg.norm(near,axis=2).min(),
        mass_g=1000.*mass.sum(),free_markers=len(released))
    flags=[]
    if fx>1.e-6 or tx>1.e-6:
        flags.append("equilibrium")
    if result["free_speed"]>=10.:
        flags.append("speed")
    return result,flags


def reconstruct(c):
    source,raw=markers(c["trial"])
    ids=marker_indices(c["mesh"],source.shape[1:3])
    sheet=rectangle(c["mesh"],c["size"],c.get("diagonal","alternate"))
    initial=resample(source[0],c["mesh"]).reshape(-1,3)
    x,check=prepare(sheet,initial,ids,c)
    signature=raw+sheet.hash()+digest(x.astype("<f8").tobytes())
    return sheet,x,ids,check,digest(signature.encode())


def solve(c,row,capture=None):
    sheet,x,ids,check,h=reconstruct(c)
    m,flags=field(sheet,x,ids,c)
    if not check["valid"]:
        flags.append("initial_shape")
    m["startup"]=check
    row.update(metrics=m,events=flags,assets_sha256=h,
               outcome="fail" if flags else "pass",cause="simulation" if flags else "none")
