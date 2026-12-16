"""Two private unnamed pipes for a 3.3.7 planner and the single CUDA parent.

No addresses, files, dynamic commands or serialized Python objects pass the
pipes. The CUDA interpreter owns all GPU buffers. The CPU process sees only
numeric arrays. Both use one scheduler lane and the same private process group.
"""
from contextlib import AbstractContextManager
import os
import struct
from time import process_time

import numpy as np

from .reach import LIMIT

HEADER = struct.Struct("<I")
MEASURE = struct.Struct("<dd")
SHAPE = (2, 17)


class Endpoint(AbstractContextManager):
    def __init__(self, reader, writer):
        self.fds = reader, writer

    def recv_into(self, buffer):
        return os.readv(self.fds[0], [buffer])

    def sendall(self, data):
        view = memoryview(data)
        while view:
            n = os.write(self.fds[1], view)
            if n <= 0:
                raise EOFError("No progress on reach pipe")
            view = view[n:]

    def close(self):
        fds, self.fds = self.fds, ()
        for fd in fds:
            os.close(fd)

    def __exit__(self, *args):
        self.close()


def channel():
    rd, wr = os.pipe()
    try:
        rd2, wr2 = os.pipe()
    except OSError:
        os.close(rd)
        os.close(wr)
        raise
    return Endpoint(rd, wr2), Endpoint(rd2, wr)


def receive(conn, length):
    data = bytearray(length)
    cursor = 0
    view = memoryview(data)
    while cursor < length:
        n = conn.recv_into(view[cursor:])
        if not n:
            raise EOFError("Incomplete local reach packet")
        cursor += n
    return data


def shape(stations):
    n = len(stations)//2
    if stations.shape != (2*n, 7) or not 1 <= n <= LIMIT:
        raise ValueError("Invalid endpoint dimensions")
    return n


def ask(conn, geometry, stations):
    count = shape(stations)
    if geometry.shape != SHAPE or not np.isfinite(geometry).all() or not np.isfinite(stations).all():
        raise ValueError("Invalid arm parameters or poses")
    conn.sendall(HEADER.pack(count)+geometry.astype("<f8", copy=False).tobytes()+
                 stations.astype("<f8", copy=False).tobytes())
    data = receive(conn, MEASURE.size+32*count)
    seconds, ms = MEASURE.unpack_from(data)
    return np.frombuffer(data, "<f8", offset=MEASURE.size).reshape(4, count), seconds, ms


def end(conn):
    conn.sendall(HEADER.pack(0))


def serve(conn, solve):
    packets = 0
    while True:
        count, = HEADER.unpack(receive(conn, HEADER.size))
        if count == 0:
            return packets
        if count > LIMIT:
            raise ValueError("Packet too large")
        start = process_time()
        raw = receive(conn, 8*(34+14*count))
        geometry = np.frombuffer(raw, "<f8", 34).reshape(SHAPE)
        stations = np.frombuffer(raw, "<f8", offset=8*34).reshape(2*count, 7)
        if not np.isfinite(geometry).all() or not np.isfinite(stations).all():
            raise ValueError("Nonfinite packet")
        values, ms = solve(geometry, stations)
        if values.shape != (4, count) or not np.isfinite(values).all() or not 0. < ms < 1.e6:
            raise ValueError("Invalid device response")
        payload = values.astype("<f8", copy=False).tobytes()
        conn.sendall(MEASURE.pack(process_time()-start, ms)+payload)
        packets += 1


class Padded:
    """One fixed-size allocation, padding with repeats of the last actual endpoint."""
    def __init__(self, screen):
        self.arrays = dict(stations=np.empty((LIMIT*2, 7)), counts=np.full(LIMIT, 2, np.int32))
        self.screen = screen(self.arrays)

    def __call__(self, geometry, stations):
        count = shape(stations)
        self.arrays["geometry"] = geometry.copy()
        self.arrays["stations"][:2*count] = stations
        self.arrays["stations"][2*count:] = stations[-1]
        result, ms = self.screen.run(self.arrays, False)
        return result["minimum"][:, :count], ms
