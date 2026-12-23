"""Third check: my own measurement of the coverage of score.compare's 95% interval and its power claim. No simulation.

    python -m check_third.cover
"""
import numpy as np
from scipy.stats import binom
from score import compare

Z = 1.959963984540054


def mine(n, g, l, z=Z):
    """Independent Tango (1998) score interval for the paired difference, bisection per (n,g,l)."""
    g, l = float(g), float(l)

    def score(d):
        A, B, C = 2 * n, -(g + l) + (2 * n - (g - l)) * d, -l * d * (1 - d)
        q = (-B + np.sqrt(max(B * B - 4 * A * C, 0.))) / (2 * A)
        var = n * (2 * q + d * (1 - d))
        return (g - l - n * d) / np.sqrt(max(var, 1e-300))

    def root(f, a, b):
        fa = f(a)
        for _ in range(100):
            m = .5 * (a + b)
            if fa * f(m) <= 0:
                b = m
            else:
                a, fa = m, f(m)
        return .5 * (a + b)
    at = (g - l) / n
    return root(lambda d: score(d) - z, -1 + 1e-12, at), root(lambda d: score(d) + z, at, 1 - 1e-12)


def cover_exact(n, gain, loss):
    """Exact coverage using score.compare.interval (vectorised over g for each changed count m)."""
    pc, total, delta = gain + loss, 0., gain - loss
    for m in range(n + 1):
        pm = binom.pmf(m, n, pc)
        if pm < 1e-13:
            continue
        g = np.arange(m + 1)
        lo, hi = compare.interval(n, g, m - g)
        pg = binom.pmf(g, m, gain / pc) if pc > 0 else (g == 0) * 1.
        total += pm * float(pg[(lo - 1e-9 <= delta) & (hi + 1e-9 >= delta)].sum())
    return total


def montecarlo(n, gain, loss, trials=8000, seed=0):
    rng = np.random.default_rng(seed)
    u = rng.random((trials, n))
    g = (u < gain).sum(1)
    l = ((u >= gain) & (u < gain + loss)).sum(1)
    lo, hi = compare.interval(n, g, l)
    delta = gain - loss
    return float(((lo - 1e-9 <= delta) & (hi + 1e-9 >= delta)).mean())


def main():
    rng = np.random.default_rng(1)
    worst = 0.
    for _ in range(300):
        n = int(rng.integers(20, 160)); g = int(rng.integers(0, n // 2 + 1)); l = int(rng.integers(0, n - g + 1))
        a, b = mine(n, g, l)
        c, d = (float(x) for x in compare.interval(n, g, l))
        worst = max(worst, abs(a - c), abs(b - d))
    print(f"my own Tango vs score.compare.interval, 300 random (n,g,l): largest gap {worst:.2e} (difference scale -1..1)")
    e = compare.interval(40, 8, 4)
    print(f"audit example 8 gained 4 lost of 40: repo {100*float(e[0]):+.1f} to {100*float(e[1]):+.1f}, mine {100*mine(40,8,4)[0]:+.1f} to {100*mine(40,8,4)[1]:+.1f}")
    print("exact coverage of the 95% interval (min..max over gain-share 0,.25,.5,.75,1), Monte Carlo half/half in ():")
    for n in (30, 60, 150):
        for ch in (.05, .10, .20, .30, .40):
            cov = [cover_exact(n, ch * fg, ch * (1 - fg)) for fg in (0., .25, .5, .75, 1.)]
            mc = montecarlo(n, ch * .5, ch * .5, seed=n * 1000 + int(100 * ch))
            print(f"  n={n:3d} changing {ch:.2f}: {100*min(cov):.1f} to {100*max(cov):.1f}%   (MC {100*mc:.1f}%)")
    print("detectable (80% power): score.compare vs my own sign-test power sum, in points")
    for n in (30, 60, 150):
        row = []
        for ch in (.10, .20, .30):
            row.append(f"ch{int(100*ch)} repo {100*compare.detectable(n, ch):.1f}/mine {100*mypower_detect(n, ch):.1f}")
        print(f"  n={n:3d}: " + "   ".join(row))


def mypower_detect(n, changing):
    from fable.report import sign_test
    ok = {m: np.array([sign_test(g, m - g) < .05 for g in range(m + 1)]) for m in range(n + 1)}

    def power(delta):
        t = 0.
        for m in range(n + 1):
            pm = binom.pmf(m, n, max(changing, delta))
            if pm < 1e-13:
                continue
            g = np.arange(m + 1)
            t += pm * float(binom.pmf(g, m, .5 * (1 + delta / max(changing, delta)))[ok[m]].sum())
        return t
    lo, hi = 0., 1.
    for _ in range(30):
        half = .5 * (lo + hi)
        lo, hi = (lo, half) if power(half) >= .8 else (half, hi)
    return hi


if __name__ == "__main__":
    main()
