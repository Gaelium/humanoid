"""Optional NVIDIA rendering for CPU MuJoCo with the project's NVML limits."""
import importlib.util
import os
import sys
import time

from .ledger import ROOT,hash_file,revision
from .telemetry import Meter,summary,MIB

# Pure Python wrapper from the CUDA environment's pinned nvidia-ml-py wheel.
NVML_SHA="e5adb2fc5764d8c0b4d622ff6ac202c86a45a14be41fcaa9ce442fa62e4e7ad6"


def binding():
    path=ROOT/".local/gpu/lib/python3.12/site-packages/pynvml.py"
    if not path.is_file() or hash_file(path)!=NVML_SHA:
        raise RuntimeError("Set up the pinned GPU environment first")
    spec=importlib.util.spec_from_file_location("pynvml",path)
    nv=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=nv
    spec.loader.exec_module(nv)
    return nv


class Render(Meter):
    """Only drawing goes to the GPU. Keep the original simulation and solver step."""
    def __init__(self,recorder):
        self.recorder=recorder
        self.fps=recorder.fps
        self.pid=os.getpid()
        self.nv=binding()
        n=self.nv
        n.nvmlInit()
        if n.nvmlDeviceGetCount()!=1:
            n.nvmlShutdown()
            raise RuntimeError("Need a unique monitored NVIDIA board for EGL")
        self.h=n.nvmlDeviceGetHandleByIndex(0)
        self.samples=[]
        self.checked=0
        self.last=None
        self.error=None
        self.wait_s=0.
        self.timeouts=self.paced=0
        self.engine=None
        self.revision=revision()
        self.check(768)
        self.last=time.monotonic()

    def read(self):
        out=super().read()
        processes=self.nv.nvmlDeviceGetGraphicsRunningProcesses(self.h)
        out["process"]=next((p.usedGpuMemory/MIB for p in processes if p.pid==self.pid),0.)
        return out

    def frame(self,*args,**kwargs):
        self.check()
        self.recorder.frame(*args,**kwargs)
        if self.engine is None:
            from OpenGL.GL import glGetString,GL_RENDERER
            self.engine=(glGetString(GL_RENDERER) or b"").decode()
            if "NVIDIA" not in self.engine:
                raise RuntimeError("NVIDIA EGL rendering was requested but not verified")
            self.recorder.renderer=self.engine
        self.samples.append(self.read())

    def finish(self):
        self.check()
        result=summary(self.samples)
        if not self.engine or result["peak_process_mib"]<=0:
            raise RuntimeError("No NVIDIA renderer or process allocation")
        return dict(result,renderer=self.engine,revision=self.revision,
                    driver=self.nv.nvmlSystemGetDriverVersion(),guard_wait_s=self.wait_s,
                    software_thermal_samples=sum(a["software"] for a in self.samples),
                    hardware_thermal_samples=sum(a["hardware"] for a in self.samples))

    def close(self):
        self.nv.nvmlShutdown()
