"""Repeat the five entries affected by the reference filter, including controls."""
from scripts.rack_times import timed,store

def commands():
    return [r for r in timed() if r["model"]!="stand"]

if __name__=="__main__":
    store("jawplan",dict(common={},cases=commands()))
