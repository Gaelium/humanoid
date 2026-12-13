"""Use the same mobile approach for a complete half-fold, including retreat."""
from scripts.challenges import store
from scripts.hybrid_trials import defaults,trial


def paired(mm):
    return dict(runtime="accelerated",common=dict(defaults(),half_fold=True,checkpoints=True),
                cases=[trial(tip,mm,task="towel") for tip in ("","ab")])


if __name__=="__main__":
    store("turncloth",paired(4))
    store("turnband",paired(2))
