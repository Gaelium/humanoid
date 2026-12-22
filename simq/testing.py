"""Tiny jobs used by tests/test_simq.py."""
import os
import time


def echo(p):
    return dict(p, pid=os.getpid(), cwd=os.getcwd())


def nap(p):
    time.sleep(p["s"])
    return p


def boom(p):
    raise ValueError("boom")
