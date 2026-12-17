"""Build the optional local conservative face screen. All numerical arrays stay owned."""
import ctypes as ct
import os
from pathlib import Path
import subprocess

import numpy as np

from .box_native import PAD
from .co_run import ROOT,require,sha


def build(folder):
    source = ROOT/"cx/box_planes.c"
    target = folder/"planes.so"
    require(folder.resolve()==folder and (ROOT/".local") in folder.parents and
            source.resolve()==source and not target.exists() and not target.is_symlink())
    flags = ["-std=c11","-fPIC","-shared","-O3","-fno-fast-math","-ffp-contract=off",
             "-Wall","-Wextra","-Werror"]
    cc = "/usr/bin/cc"
    env = dict(os.environ,TMPDIR=str(folder))
    subprocess.run([cc,*flags,str(source),"-o",str(target),"-lm"],check=True,env=env)
    info = dict(source=sha(source.read_bytes()),binary=sha(target.read_bytes()),flags=flags,
                version=subprocess.check_output([cc,"--version"],text=True).splitlines()[0])
    fun = ct.CDLL(str(target)).visible_pairs
    fun.argtypes = [ct.c_int,ct.c_int,*([ct.c_void_p]*6),ct.c_double,ct.c_void_p]
    fun.restype = ct.c_int
    return fun,info


def select(fn,first,second,size,radius,positions,matrices,band):
    """Bind once to validated fixed model buffers. Consume the returned slice immediately."""
    n,k = len(radius),len(first)
    require(0<n<=1_000_000 and 0<k<2**31 and 0.<band<=.1 and
            first.shape==second.shape==(k,) and np.issubdtype(first.dtype,np.integer)
            and np.issubdtype(second.dtype,np.integer) and (first>=0).all() and
            (first<second).all() and (second<n).all())
    a,b = (np.ascontiguousarray(d,dtype=np.int32) for d in (first,second))
    for arr,shape in zip((size,radius,positions,matrices),((n,3),(n,),(n,3),(n,9))):
        require(arr.shape==shape and arr.dtype==np.float64 and arr.flags.c_contiguous
                and arr.flags.aligned and np.isfinite(arr).all())
    require((radius>=0).all() and (size>=0).all() and a.flags.aligned and b.flags.aligned)
    ids = np.empty(k,np.int32)
    # Keep all owners referenced. Do not cache addresses alone.
    buffers = (a,b,size,radius,positions,matrices,ids)
    args = (k,n,*(v.ctypes.data for v in buffers[:-1]),band+PAD,ids.ctypes.data)
    def one(current):
        require(current.ctypes.data==buffers[4].ctypes.data and current.shape==(n,3) and
                np.isfinite(current).all() and np.max(np.abs(current))<100. and
                np.isfinite(matrices).all() and np.max(np.abs(matrices))<1.00001)
        length = fn(*args)
        require(0<=length<=k)
        return ids[:length]
    return one
