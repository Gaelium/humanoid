"""F41d. What two sets of three spot readings could recover from a printed label."""
from itertools import product
from math import asin,pi
import numpy as np
from scipy import fft,ndimage

from . import opposed_model as op

PATTERNS=(("continuous",600),("screen",600),("screen",1200),("square",600))
BLUR=(.50,.40,.60)
CASES=("nominal","shaft","label","tab","blocked")
LABEL=(19.8,22.8)
OFFSET=.035
SAMPLES=720
MARGIN=pi*op.PITCH/op.PERIODS-op.TRAVEL
SIGNS=np.asarray(list(product((-1.,1.),repeat=6)))
FAST=op.allowance(0.,True,0.,"fast",adc=np.inf)["total_um"]


def order(n=16):
    if n<1 or n&(n-1):
        raise ValueError("Binary halftone matrix required")
    a=np.zeros((1,1),dtype=int)
    while len(a)<n:
        a=np.block([[4*a,4*a+2],[4*a+3,4*a+1]])
    return (a+.5)/(n*n)


def pixels(key,dpi):
    """Two inches square. Columns point along +Y, rows toward -Z."""
    if (key,dpi) not in PATTERNS:
        raise ValueError("Missing label registration")
    n=2*dpi
    axis=(np.arange(n)-(n-1)*.5)*(25.4/dpi)
    y,z=axis[None,:],-axis[:,None]
    r=np.hypot(y,z)
    inside=(r>=LABEL[0])&(r<=LABEL[1])
    ring=np.cos(op.PERIODS*np.arctan2(z,y))
    if key=="square":
        signal=np.where(ring>=0.,.90,.10)
    elif key=="screen":
        t=order()
        tile=np.arange(n)%len(t)
        signal=((.5+.4*ring)>t[tile[:,None],tile[None,:]]).astype(float)
    else:
        signal=.5+.4*ring
    return signal,inside


def fields(key,dpi):
    signal,inside=pixels(key,dpi)
    n=len(signal)
    # The two-inch field has a uniform exterior on all sides. The nearest
    # periodic image of the annulus is more than ten sigmas from the samples.
    plane=fft.rfft2(np.where(inside,signal,.10),workers=1)
    del signal,inside
    f=fft.fftfreq(n,d=25.4/dpi)
    radius=-2*pi**2*(f[:,None]**2+f[None,:n//2+1]**2)
    for sigma in BLUR:
        yield sigma,fft.irfft2(plane*np.exp(radius*sigma**2),workers=1)


def samples(field,theta,face,case,midpoint=OFFSET):
    """Perturb one condition at a time. No post-perturbation calibration."""
    if case not in CASES or field.shape[0]!=field.shape[1]:
        raise ValueError("Unregistered optical experiment")
    sign=1 if face else -1
    scale=len(field)/50.8
    stationary=op.angles(face)
    centers=np.exp(1j*stationary)*(op.RADIUS*.001+1j*midpoint)
    if case=="shaft":
        centers-=sign*.050
    if case=="tab" and face:
        centers[0]+=.025j*np.exp(1j*stationary[0,1])
    local=np.exp(-1j*theta[:,None,None])*centers
    if case=="label":
        local-=sign*.050
    mid=.5*(len(field)-1)
    u=ndimage.map_coordinates(field,[mid-scale*local.imag,mid+scale*local.real],order=1,mode="constant",cval=.10)
    if case=="blocked" and face:
        u[:,0,0]=.10
    counts=np.rint(2048.+(u-.50)*(op.ADC/.40))
    clipped=int(np.sum((counts<=0.)|(counts>=4095.)))
    return ((np.clip(counts,0.,4095.)-2048.)/op.ADC).reshape(len(theta),6),clipped


def design(theta):
    angle=theta*op.PERIODS
    return np.stack((np.ones(len(theta)),np.cos(angle),np.sin(angle)),axis=-1)


def fit(field,theta,face):
    raw,clip=samples(field,theta,face,"nominal")
    assert clip==0
    coeff=np.linalg.lstsq(design(theta),raw,rcond=None)[0]
    matrix=np.linalg.pinv(coeff[1:])
    weights=matrix[:,0]+1j*matrix[:,1]
    return coeff,weights


def score(field,theta,face,case,cal):
    raw,clip=samples(field,theta,face,case)
    coeff,weights=cal
    phasor=(raw-coeff[0])@weights
    signal=np.abs(phasor)
    err=np.angle(phasor*np.exp(-1j*theta*op.PERIODS))*op.PITCH/op.PERIODS
    # Maximize the linear projection of a channelwise perturbation over
    # all 64 sign corners, then bound the angular error about each vector.
    disk=.005*np.max(np.abs(SIGNS@weights))
    room=signal.min()-disk
    residual=asin(min(1.,disk/max(1.e-12,signal.min())))*op.PITCH/op.PERIODS
    return dict(peak_um=np.abs(err).max(),rms_um=np.sqrt(np.mean(err**2)),
                min_ac=signal.min(),max_ac=signal.max(),readable=int(np.sum(signal>.5)),
                clipped=clip,residual_um=residual,signal_left=room,
                min_pp=float(np.min(np.ptp(raw,axis=0)))),err


def results():
    cal_angle=np.arange(SAMPLES)*(2*pi/SAMPLES)
    test_angle=(np.arange(SAMPLES)+.5)*(2*pi/SAMPLES)
    gains=[]
    rows=[]
    traces=[]
    for key,dpi in PATTERNS:
        for width,field in fields(key,dpi):
            if width==.50:
                coeffs={face:fit(field,cal_angle,face) for face in (True,False)}
                for side,(coeff,weights) in coeffs.items():
                    for i,(column,w) in enumerate(zip(coeff.T,weights,strict=True)):
                        gains.append(dict(pattern=key,dpi=dpi,side="input" if side else "output",
                              channel=i,dc=column[0],cos=column[1],sin=column[2],
                              gain=np.linalg.norm(column[1:]),weight_re=w.real,weight_im=w.imag))
            for case in CASES:
                x=dict(pattern=key,dpi=dpi,sigma_mm=width,case=case)
                data=[]
                curves=[]
                for face in (True,False):
                    m,err=score(field,test_angle,face,case,coeffs[face])
                    x.update({("in_" if face else "out_")+k:v for k,v in m.items()})
                    data.append(m)
                    curves.append(err)
                a,b=data
                err=a["peak_um"]+b["peak_um"]
                timed=err+FAST
                bound=timed+a["residual_um"]+b["residual_um"]
                readable=min(a["min_ac"],b["min_ac"])>.50 and not (a["clipped"] or b["clipped"])
                x.update(sum_um=err,fast_um=timed,combined_um=bound,wrap_risk=bool(timed>=MARGIN),
                         good_signal=bool(readable),sample_gate=bool(readable and err<=op.LIMIT),
                         timed_gate=bool(readable and timed<=op.LIMIT),
                         budget_gate=bool(readable and bound<=op.LIMIT and min(a["signal_left"],b["signal_left"])>.50))
                rows.append(x)
                if width==.5 and case in ("nominal","blocked"):
                    for i,angle in enumerate(test_angle):
                        traces.append(dict(pattern=key,dpi=dpi,case=case,angle_deg=round(np.rad2deg(angle),2),
                            input_um=curves[0][i],output_um=curves[1][i]))
    def rounded(values):
        return [{k:round(float(v),8) if isinstance(v,(float,np.floating)) else v for k,v in r.items()} for r in values]
    return rounded(rows),rounded(gains),rounded(traces)
