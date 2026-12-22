"""Offline adaptation of bimanual-fold E1, see NOTICE.MIT and SOURCES.md.

Optical x is right, y down, z forward. Extrinsics are metres.
No scene labels, ground truth, camera service or control interface.
"""
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
import time
import numpy as np

FROZEN_HASH = "c40d351001c398fcc4e754c26c0bb9d0963a6e90a61657743a344d263c4f10e2"
MODULE_HASH = "f3a74210ec8031daa2cb7895c68c9ecfe20c859adfeb027609f6a632b24b6197"


def check(condition, message):
    if not condition:
        raise ValueError(message)


def matcher():
    import cv2
    from . import sgbm
    check(sha256(Path(sgbm.__file__).read_bytes()).hexdigest()==MODULE_HASH and
          sgbm.FROZEN.digest()==FROZEN_HASH, "Unexpected matcher")
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    check(not cv2.ocl.useOpenCL(), "Unexpected device")
    return sgbm


@dataclass(frozen=True)
class Pair:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    baseline_m: float
    near_m: float
    far_m: float

    def __post_init__(self):
        check(type(self.width) is int and type(self.height) is int and
              16 < self.width <= 2208 and 8 < self.height <= 1242, "Resolution outside the port")
        check(np.isfinite([self.fx,self.fy,self.cx,self.cy,self.baseline_m,self.near_m,self.far_m]).all()
              and min(self.fx,self.fy)>0 and 0<=self.cx<self.width and 0<=self.cy<self.height
              and 0 < self.baseline_m < .20 and 0 < self.near_m < self.far_m < 65.,
              "Invalid calibration or non-metric baseline")

    @classmethod
    def mounted(cls,camera):
        check((camera.width,camera.height,camera.f)==(512,384,375.), "Unexpected planner image")
        return cls(512,384,375.,375.,255.5,191.5,.063,.28,3.)

    @classmethod
    def rectified(cls,width,height,p1,p2,near_m,far_m):
        """P1 = K[I|0], P2 = K[I|-B,0,0]. Reject skew and unaligned principal points."""
        a,b = np.asarray(p1,float),np.asarray(p2,float)
        check(a.shape==b.shape==(3,4) and np.isfinite([a,b]).all() and a[0,0]>0,
              "Expected two finite rectified projections")
        fx,fy,cx,cy = a[0,0],a[1,1],a[0,2],a[1,2]
        expected = np.array([[fx,0,cx,0],[0,fy,cy,0],[0,0,1,0]])
        check(np.allclose(a,expected,rtol=0,atol=1e-9), "Invalid left projection")
        expected[0,3] = b[0,3]
        check(np.allclose(b,expected,rtol=0,atol=1e-9), "Require zero-disparity rectification")
        return cls(width,height,fx,fy,cx,cy,-b[0,3]/fx,near_m,far_m)

    def centers(self,camera):
        """The original look ray passes through the middle of the stereo housing."""
        axes = np.asarray(camera.axes,float)
        mid = np.asarray(camera.eye,float)
        check(axes.shape==(3,3) and mid.shape==(3,) and np.isfinite(mid).all() and
              np.allclose(axes@axes.T,np.eye(3),rtol=0,atol=1e-10) and np.linalg.det(axes)>0,
              "Invalid optical frame")
        d = self.baseline_m*.5*axes[0]
        return mid-d,mid+d

    def interval(self):
        s = matcher()
        low,n = s.disparity_range(self.fx,self.baseline_m,self.near_m,self.far_m,2.)
        check(n<=s.MAX_NUM_DISPARITIES and n%16==0 and
              max(0,low+n)-min(0,low)+s.FROZEN.block_size<self.width,
              "Insufficient disparity budget or image width")
        return low,n

    def validate(self,im):
        check(isinstance(im,np.ndarray) and im.shape in ((self.height,self.width),(self.height,self.width,3))
              and im.dtype==np.uint8,"Expected native-size uint8 grey or RGB image")

    def rectify(self,im,k,d,r,lens):
        """Use per-session raw calibration and the matching rectification rotation."""
        import cv2
        self.validate(im)
        k,r = np.asarray(k,float),np.asarray(r,float)
        d = np.asarray(d,float).reshape(-1)
        check(k.shape==r.shape==(3,3) and np.isfinite([k,r]).all() and np.isfinite(d).all()
              and np.allclose(r@r.T,np.eye(3),atol=1e-6,rtol=0) and np.linalg.det(r)>0
              and min(k[0,0],k[1,1])>0 and np.array_equal(k[2],[0.,0.,1.]),
              "Raw calibration or rectification rotation invalid")
        check((lens=="brown" and len(d) in (4,5,8,12,14)) or (lens=="fisheye" and len(d)==4),
              "Explicit distortion model and coefficients required")
        new = np.array([[self.fx,0,self.cx],[0,self.fy,self.cy],[0,0,1.]])
        lib = cv2 if lens=="brown" else cv2.fisheye
        x,y = lib.initUndistortRectifyMap(k,d,r,new,(self.width,self.height),cv2.CV_32FC1)
        valid = (x>=0)&(x<=self.width-1)&(y>=0)&(y<=self.height-1)
        return cv2.remap(im,x,y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT),valid

    def landmarks(self,left,right):
        left,right = np.asarray(left,float),np.asarray(right,float)
        check(left.shape==right.shape and left.ndim==2 and left.shape[1]==2 and len(left)>=12
              and np.isfinite([left,right]).all(),"Need 12 paired, independent image landmarks")
        for x in (left,right):
            check((x>=0).all() and (x<[self.width,self.height]).all() and
                  len(set(map(tuple,x)))==len(x),"Landmarks must be distinct and in frame")
        check(len(set(map(tuple,left>=[self.cx,self.cy])))==4,"Cover every quadrant")
        dy = abs(left[:,1]-right[:,1])
        dx = left[:,0]-right[:,0]
        check(np.median(dy)<=.5 and np.percentile(dy,95)<=1 and (dx>0).all(),"Rectification failed")
        return dict(median_px=float(np.median(dy)),p95_px=float(np.percentile(dy,95)),
                    min_signed_px=float(dx.min()),max_signed_px=float(dx.max()))

    def depth(self,disparity):
        d = np.asarray(disparity,float)
        check(d.shape==(self.height,self.width),"Disparity shape")
        z = np.full(d.shape,np.nan)
        np.divide(self.fx*self.baseline_m,d,out=z,where=np.isfinite(d)&(d>0))
        z[~((z>self.near_m)&(z<self.far_m))] = np.nan
        return z

    def match(self,left,right,*,valid=None):
        self.validate(left)
        self.validate(right)
        check(left.shape==right.shape,"Input channels differ")
        s = matcher()
        low,n = self.interval()
        tick = time.perf_counter()
        disp = s.compute_disparity(left,right,s.FROZEN,low,n)
        if valid is not None:
            a,b = valid
            check(a.shape==b.shape==disp.shape and a.dtype==b.dtype==np.bool_,"Expected validity masks")
            v,u = np.nonzero(np.isfinite(disp))
            x = u-disp[v,u]
            lo,hi = np.floor(x).astype(int),np.ceil(x).astype(int)
            keep = ((lo>=0)&(hi<self.width)&a[v,u]&
                    b[v,lo.clip(0,self.width-1)]&b[v,hi.clip(0,self.width-1)])
            disp[v[~keep],u[~keep]] = np.nan
        z = self.depth(disp)
        return z,dict(min_disparity=low,disparities=n,seconds=time.perf_counter()-tick,
                      missing=int((~np.isfinite(z)).sum()),pixels=int(z.size),matcher=s.FROZEN.digest())

    def project(self,z,camera):
        """Reproject left optical depth to the original 512 x 384 planner at the same orientation."""
        check((camera.width,camera.height,camera.f)==(512,384,375.),"Unknown planner calibration")
        z = np.asarray(z,float)
        check(z.shape==(self.height,self.width),"Optical depth shape")
        v,u = np.nonzero(np.isfinite(z)&(z>max(.28,self.near_m))&(z<min(3.,self.far_m)))
        values = z[v,u]
        cols = ((u-self.cx)/self.fx-.5*self.baseline_m/values)*camera.f+255.5
        rows = (v-self.cy)*camera.f/self.fy+191.5
        x,y = np.floor(cols+.5).astype(int),np.floor(rows+.5).astype(int)
        ok = (x>=0)&(x<512)&(y>=0)&(y<384)
        depth = np.full((384,512),np.inf)
        np.minimum.at(depth,(y[ok],x[ok]),values[ok])
        depth[~np.isfinite(depth)] = 0.
        return np.rint(depth*1000).astype(np.uint16)


def material(depth,reference,region,edge):
    """Error on supported pixels only. Never condition missing fraction on successful matches."""
    z,ref = np.asarray(depth,float),np.asarray(reference,float)
    check(z.ndim==2 and region.shape==edge.shape==z.shape==ref.shape and
          edge.dtype==region.dtype==np.bool_ and region.any() and not (edge&~region).any(),
          "Invalid material mask")
    found = np.isfinite(z)&(z>0)&region
    both = found&np.isfinite(ref)&(ref>0)
    result = dict(mask=int(region.sum()),valid=int(found.sum()),compared=int(both.sum()),
                  edge=int((both&edge).sum()),missing_pct=100.*float((region&~found).sum())/region.sum(),
                  bias_mm=None,median_mm=None,p95_mm=None,edge_mae_mm=None)
    if both.any():
        delta = 1000.*(z[both]-ref[both])
        result.update(bias_mm=float(delta.mean()),median_mm=float(np.median(abs(delta))),
                      p95_mm=float(np.percentile(abs(delta),95)))
    if (both&edge).any():
        result["edge_mae_mm"] = float(1000.*abs(z[both&edge]-ref[both&edge]).mean())
    return result
