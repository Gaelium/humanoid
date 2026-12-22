"""Exercise loss of a dummy supervisor with an idle and a SIGSTOPed child."""
import os
import select
import signal
import subprocess
import sys
from unittest import TestCase, skipUnless

from cx import cool


@skipUnless(sys.platform == "linux" and hasattr(os,"pidfd_open"),"Isolated Linux worker")
class ParentGuard(TestCase):
    def test_identical_command_and_armed_after_exec(self):
        code = """import ctypes,os,signal,sys
v=ctypes.c_int()
assert not ctypes.CDLL(None).prctl(2,ctypes.byref(v),0,0,0)
assert v.value==signal.SIGKILL and os.read(int(sys.argv[1]),1)==b'X'
print(os.getpid(),os.getppid(),sys.argv[2])
"""
        r,w = os.pipe()
        with os.fdopen(r,"rb"), os.fdopen(w,"wb"):
            os.write(w,b"X")
            args = [sys.executable,"-I","-B","-c",code,str(r),"token"]
            with subprocess.Popen(cool.watched(args),stdout=subprocess.PIPE,pass_fds=(r,),
                                  start_new_session=True,text=True) as p:
                line,_ = p.communicate(timeout=20)
                self.assertEqual(p.returncode,0)
                self.assertEqual(line.strip(),f"{p.pid} {os.getpid()} token")

    def test_startup_race_is_fatal(self):
        cmd = cool.watched([sys.executable,"-I","-c","print('should never run')"])
        cmd[6] = str(os.getppid())
        status = subprocess.run(cmd,capture_output=True,timeout=20)
        self.assertNotEqual(status.returncode,0)
        self.assertEqual(status.stdout,b"")
        self.assertIn(b"Missing thermal supervisor",status.stderr)

    def test_termination_while_running_or_paused(self):
        # The tiny child reports its own pid, then waits. Its parent exits on request.
        child = ("import os,signal;print(os.getpid(),flush=True);"
                 "signal.alarm(25);signal.pause()")
        parent = """import os,subprocess,sys
from cx import cool
p=subprocess.Popen(cool.watched([sys.executable,'-I','-B','-c',sys.argv[1]]),start_new_session=True)
sys.stdin.readline()
os._exit(0)
"""
        for stopped in (False,True):
            with subprocess.Popen([sys.executable,"-B","-s","-c",parent,child],
                                  stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as p:
                self.assertTrue(select.select([p.stdout],[],[],20)[0])
                pid = int(p.stdout.readline())
                fd = os.pidfd_open(pid)
                try:
                    if stopped:
                        signal.pidfd_send_signal(fd,signal.SIGSTOP)
                        from pathlib import Path
                        from time import monotonic,sleep
                        limit = monotonic()+10
                        while (Path("/proc")/str(pid)/"stat").read_text().split()[2] != "T":
                            self.assertLess(monotonic(),limit)
                            sleep(.01)
                    p.stdin.write("done\n")
                    p.stdin.flush()
                    self.assertEqual(p.wait(timeout=20),0)
                    self.assertEqual(select.select([fd],[],[],10)[0],[fd])
                finally:
                    if not select.select([fd],[],[],0)[0]:
                        signal.pidfd_send_signal(fd,signal.SIGKILL)
                    os.close(fd)
