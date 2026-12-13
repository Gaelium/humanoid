"""Local 200 Hz hand sensing. Keep observation latency separate from drive latency."""
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class HandFrame:
    pairs:tuple
    openings:tuple

    @classmethod
    def read(cls,sensor):
        return cls((sensor.contacts("a"),sensor.contacts("b")),tuple(sensor.gap()))

    def contacts(self,tag=None):
        return sum(self.pairs) if tag is None else self.pairs["ab".index(tag)]

    def gap(self):
        return self.openings


class Delay:
    """Copy sampled values into an ordered queue. No read before the first delivery."""

    def __init__(self,ms):
        if ms%5 or not 0<=ms<=100:
            raise ValueError("Use whole 5 ms samples, 0 to 100 ms")
        self.samples=int(ms//5)
        self.queue=deque()
        self.start=None
        self.count=0

    def transfer(self,t,value):
        if self.start is None:
            self.start=t
        if abs(t-(self.start+.005*self.count))>1.e-6:
            raise ValueError("Sampled channel needs a 200 Hz clock")
        self.count+=1
        self.queue.append(value)
        if len(self.queue)>self.samples:
            return self.queue.popleft()
        return None


class Link:
    def __init__(self,ms):
        self.ms=ms
        self.wrist=Delay(ms)
        self.hand=Delay(ms)

    def normals(self,t,forces):
        return self.wrist.transfer(t,tuple(float(a[2]) for a in forces))

    def grip(self,t,sensor):
        return self.hand.transfer(t,HandFrame.read(sensor))

    def report(self):
        return dict(feedback_ms=self.ms,hand_frames=self.hand.count,wrist_frames=self.wrist.count)
