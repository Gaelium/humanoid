"""Pair the current general-purpose ends on one free heterogeneous stack."""
from scripts.challenges import store
from scripts.hybrid_trials import defaults,trial


def stack(h):
    return dict(runtime="accelerated",common=dict(defaults(),checkpoints=True),
                cases=[trial(k,h,task="pile") for k in ("ab","")])


if __name__=="__main__":
    store("pilelift",stack(4))
    store("pileband",stack(2))
