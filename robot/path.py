"""Rest-to-rest quintics. Each row specifies time followed by target values."""
import bisect
import numpy as np


class Path:
    def __init__(self, rows):
        array = np.asarray(rows, dtype=float)
        self.t, self.values = array[:, 0].tolist(), array[:, 1:]
        if any(x <= 0 for x in np.diff(self.t)):
            raise ValueError("time must increase")
        self.duration = self.t[-1]

    def at(self, time):
        i = min(len(self.t)-2, max(0, bisect.bisect_right(self.t, time)-1))
        h = self.t[i+1]-self.t[i]
        s = min(1., max(0., (time-self.t[i])/h))
        delta = self.values[i+1]-self.values[i]
        return (self.values[i] + delta*(s**3*(10-15*s+6*s*s)),
                delta*(30*s*s*(1-s)**2/h))
