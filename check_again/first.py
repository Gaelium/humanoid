"""Reads a batch of check_again.start: what does the first reading say about the zeros? python -m check_again.first BATCH"""
import sys

import numpy as np

from .show import last

ROT = np.arange(12) % 6 != 0
LABEL = [*(f"load {t}{j}" for t in "ab" for j in range(6)), "jaw a", "jaw b", "jaw_load a", "jaw_load b", "wrist_N a", "wrist_N b", "base x", "base yaw", "t", "age", "fresh"]


def main(name):
    rows = [z for x in last(name) for z in x["record"]]
    ran = [z for z in rows if z.get("worlds")]
    print(f"{len(rows)} requests, {len(ran)} with a plan; per request 4 conditions and 2 more draws of the first-build errors")
    a = lambda key, w: np.array([z["worlds"][w][key] for z in ran])
    print("joint readings with the same bits in all 6 worlds:", sum(len({w["q"] for w in z["worlds"]}) == 1 for z in ran), "of", len(ran))
    names = [w["name"] + (" other draw" if w["other"] else "") for w in ran[0]["worlds"]]
    rest = np.array([[np.frombuffer(bytes.fromhex(w["rest"])) for w in z["worlds"]] for z in ran])
    for i, label in enumerate(LABEL):
        v = rest[:, :, i]
        if np.isnan(v).all():
            continue
        differs = [(v[:, w] != v[:, 0]).sum() for w in range(1, 6)]
        if any(differs):
            print(f"  {label}: differs from the reading without error in", dict(zip(names[1:], map(int, differs))), "of", len(ran), "requests; largest difference", float(np.abs(v - v[:, :1]).max()),
                  "mean by world", dict(zip(names, v.mean(axis=0).round(3).tolist())), "standard deviation over requests", v[:, 0].std().round(3))
    got, inj, own, res = (a(k, 3)[:, ROT] for k in ("got", "injected", "own", "res"))
    c = lambda x, y: float(np.corrcoef(x.ravel(), y.ravel())[0, 1])
    print(f"first build, {got.size} rotary joints: first reading minus plan, largest {np.abs(got).max():.2f} mrad, {np.abs(got / res).max():.2f} encoder steps; correlation with the injected zero {c(got, inj):+.3f}, "
          f"with the robot's own zero {c(got, own):+.3f}, with the sum {c(got, own + inj):+.3f}")
    rng = np.random.default_rng(0)
    null = [c(got, inj[rng.permutation(len(inj))]) for _ in range(2000)]
    print(f"  the same with the injected zeros of other requests: 95% within {np.percentile(null, 2.5):+.3f} to {np.percentile(null, 97.5):+.3f}")
    print(f"  own zero: rms {np.sqrt((own ** 2).mean()):.2f} mrad, largest {np.abs(own).max():.2f}; what is left of it when the first reading is taken off: rms {np.sqrt(((own - got) ** 2).mean()):.2f}")
    print(f"  injected zero: rms {np.sqrt((inj ** 2).mean()):.2f} mrad; what is left of the sum when the first reading is taken off: {np.sqrt(((own + inj) ** 2).mean()):.3f} -> {np.sqrt(((own + inj - got) ** 2).mean()):.3f}")
    print("  hand moved at the stow by the own zero, median mm", np.median(a("tcp_own_mm", 3)).round(2), "by the injected zero", np.median(a("tcp_injected_mm", 3)).round(2))
    print("true joints against stow minus injected zero, largest difference", a("true", 3).max(), "mrad; contacts at the start equal in all worlds:", sum(len({w["contacts"] for w in z["worlds"]}) == 1 for z in ran), "of", len(ran))
    # is the wrist force a way in? One linear fit per hand from the difference in force to the zeros and to the condition
    for n, k in enumerate("ab"):
        d = (rest[:, 1:, 16 + n] - rest[:, :1, 16 + n]).ravel()
        z = np.array([[w["injected"][6 * n + 1:6 * n + 6] for w in q["worlds"][1:]] for q in ran]).reshape(-1, 5)
        print(f"  hand {k}: force without error minus force with error against each injected zero (yaw..roll), correlation", [round(c(d, z[:, j]), 2) for j in range(5)])


if __name__ == "__main__":
    main(sys.argv[1])
