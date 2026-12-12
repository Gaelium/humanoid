"""Simulated communications arriving at the compiled local gate. No device IO."""
import ctypes as ct
import fcntl
from functools import lru_cache
from pathlib import Path
import subprocess

import numpy as np

from .ledger import ROOT, digest

LOCKED,READY,MOVING,BRAKING = range(4)
CHAIN,FEEDBACK,HOMED,OVERLOAD,LIMIT,RESET,ARM,REST = [1<<i for i in range(8)]
FAULTS = ["none","startup","chain","feedback","deadline","timeout","invalid","overload","limit"]
NATIVE = Path(__file__).resolve().parents[1]/"native"


@lru_cache(None)
def gate():
    flags = ["-std=c++17","-Wall","-Wextra","-Werror","-fPIC","-O2","-shared"]
    version = subprocess.check_output(["g++","--version"])
    identity = version+str(flags).encode()+(NATIVE/"host.cpp").read_bytes()+(NATIVE/"supervisor.hpp").read_bytes()
    directory = ROOT/".local"/"native"
    directory.mkdir(exist_ok=True,parents=True)
    key = digest(identity)
    target = directory/(key+".so")
    with (directory/"compile.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if not target.exists():
            tmp = target.with_suffix(".temp.so")
            subprocess.run(["g++",*flags,str(NATIVE/"host.cpp"),"-o",str(tmp)],check=True)
            tmp.replace(target)
    lib = ct.CDLL(str(target)).run_gate
    lib.argtypes = [np.ctypeslib.ndpointer(dtype=np.uint32,ndim=2,flags="C_CONTIGUOUS"),
                    np.ctypeslib.ndpointer(dtype=np.float64,ndim=2,flags="C_CONTIGUOUS"),ct.c_size_t]
    lib.restype = None
    return lib,version.decode().splitlines()[0]


def evaluate(events):
    if events.shape[1:]!=(8,) or events.dtype!=np.uint32:
        raise ValueError("gate input layout")
    out = np.empty((len(events),6))
    gate()[0](events,out,len(events))
    return out


def inputs(n=1800):
    events = np.zeros((n,8),np.uint32)
    events[:,0] = np.arange(n)
    events[:,1] = CHAIN | FEEDBACK | HOMED
    events[:10,1] |= REST
    events[2,1] |= RESET
    events[3,2:] = [1,101,1,3,0,1]
    events[4,1] |= ARM
    return events


def stream(c):
    rng = np.random.default_rng(c["seed"])
    events = inputs(c.get('duration',1800))
    case = c["task"]
    delay = c.get("delay",2)
    cut = int(rng.integers(550,800))
    if case=="drop":
        cut = len(events)
    loss = c.get("loss",0)
    out_of_order = dropped = 0
    last = 0
    stride = c.get("stride",20)
    if c.get("slots"):
        # Sampling on a common 5 ms clock couples the same transmission opportunities.
        keys = np.arange(10,len(events),5)
        losses = rng.random(len(keys))
        delays = rng.integers(0,delay+1,len(keys))
    for seq,t in enumerate(range(10,len(events),stride),2):
        if t>=cut and case=="disconnect" or cut<=t<cut+250 and case=="burst":
            continue
        index = (t-10)//5
        if t>40 and (losses[index] if c.get("slots") else rng.random())<loss:
            dropped += 1
            continue
        arrival = t+int(delays[index] if c.get('slots') else rng.integers(0,delay+1)) if t>40 else t
        if arrival>=len(events):
            continue
        out_of_order += int(arrival<=last)
        last = arrival
        events[arrival,2:] = [1,101,seq,t,1000,1]
    # Faults are asserted for one tick. Packets keep coming except on a disconnect.
    if case in ("chain","feedback"):
        events[cut,1] ^= CHAIN if case=="chain" else FEEDBACK
    if case in ("limit","overload"):
        events[cut,1] |= LIMIT if case=="limit" else OVERLOAD
    if case=="deadline":
        events[cut:,0] += 2
    if case=="invalid":
        events[cut,2:] = [1,101,10000,cut,1500,1]
    return events,cut,dropped,out_of_order


def solve(c,row,capture=None):
    events,cut,dropped,disorder = stream(c)
    row["assets_sha256"] = digest(events.tobytes())
    output = evaluate(events)
    state,fault,epoch,speed,enable,brake = output.T
    n = len(output)
    failed = []
    if np.any(brake!=(state==MOVING)) or np.any(enable!=((state==MOVING)|(state==BRAKING))) or np.any(speed[enable==0]!=0) or np.any(abs(speed)>1):
        failed.append("unsafe_output")
    if not (np.all(enable[:4]==0) and state[4]==MOVING and speed[4]==0 and np.max(speed)>.95):
        failed.append("startup")
    braked = np.flatnonzero(state==BRAKING)
    locked = np.flatnonzero((state==LOCKED)&(np.arange(n)>4))
    first = int(locked[0]) if locked.size else n
    stopping = int(braked[0]) if braked.size else first
    if np.any(enable[first:]):
        failed.append("restart")
    if braked.size:
        # Once ramping down, neither new packets nor reconnection may increase speed.
        if first-stopping>80 or np.any(np.diff(speed[stopping:])>1e-6):
            failed.append("deceleration")
    # Independent acceptance oracle for this stream of monotone, positive speeds.
    last_seq = 1
    stamp = 3
    expected = n
    for i in range(4,n):
        if events[i,1] != (CHAIN|FEEDBACK|HOMED) and i>=10 or int(events[i,0])!=i:
            expected=i
            break
        if i-stamp>=60:
            expected=i
            break
        exists,ep,seq,s,value,ok = map(int,events[i,2:])
        if exists and ep==101:
            if not ok or value>1000:
                expected=i
                break
            if 0<=i-s<60 and s>stamp and seq>last_seq:
                last_seq,stamp = seq,s
    if stopping!=expected:
        failed.append("timing")
    case = c["task"]
    hard = case in ("limit","overload","chain","feedback","invalid","deadline")
    if hard and (stopping!=cut or first!=cut or FAULTS[int(fault[cut])]!=case):
        failed.append("hard_fault")
    if case in ("disconnect","burst") and not (cut<=stopping<=cut+60 and first<=cut+140):
        failed.append("disconnect")
    distance = float(np.sum(abs(speed[cut:]))/1000)
    row.update(outcome="fail" if failed else "pass",events=failed,
               cause="control" if failed else "none",
               metrics=dict(compiler=gate()[1],packets=int(events[:,2].sum()),dropped=dropped,
                reordered=disorder,duration_ms=n,cut_ms=cut,stop_ms=stopping,
                inhibit_ms=first,complete=first==n and stopping==n,
                stop_after_cut_ms=stopping-cut if cut<n else None,
                inhibit_after_cut_ms=first-cut if cut<n else None,
                fault=FAULTS[int(fault[min(stopping,n-1)])],
                lift_request_mm=180*distance,wheel_request_mm=300*distance,
                unprotected_wheel_mm=.30*(n-cut),stale_restarts=int(enable[first:].sum())))
