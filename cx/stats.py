"""Descriptive intervals on fixed development samples. Inputs are paired credits."""
from math import sqrt
from statistics import NormalDist

from scipy.stats import beta


def wilson(k, n, alpha=.05):
    if not (0 <= k <= n and n > 0 and 0 < alpha < 1):
        raise ValueError("Expected successes between zero and a positive n")
    z = NormalDist().inv_cdf(1 - alpha/2)
    c = k + z*z/2
    h = z * sqrt(k*(1-k/n) + z*z/4)
    return [max(0., (c-h)/(n+z*z)), min(1., (c+h)/(n+z*z))]


def discordant_interval(gains, losses, n, alpha=.05):
    """95% simultaneous lower and upper bounds for P(gain) minus P(loss).

    Subtract Bonferroni-protected exact binomial limits for discordant
    categories. Does not assume independent arms of the comparison. These
    descriptive intervals assume independent requests with common probabilities.
    """
    if min(gains, losses) < 0 or gains+losses > n or not n or not 0 < alpha < 1:
        raise ValueError("Bad discordance counts")

    def limits(k):
        lo = 0. if not k else beta.ppf(alpha/4, k, n-k+1)
        hi = 1. if k == n else beta.ppf(1-alpha/4, k+1, n-k)
        return float(lo), float(hi)

    a, b = limits(gains), limits(losses)
    return [a[0]-b[1], a[1]-b[0]]


def paired(a, b):
    if not len(a) or len(a) != len(b) or any(x not in (0, 1) for v in (a, b) for x in v):
        raise ValueError("Expected matched binary data")
    n = len(a)
    gains = sum(int(j > i) for i, j in zip(a, b, strict=True))
    losses = sum(int(j < i) for i, j in zip(a, b, strict=True))
    return dict(n=n, old=int(sum(a)), new=int(sum(b)), gains=gains, losses=losses,
                old95=wilson(sum(a), n), new95=wilson(sum(b), n), delta=(gains-losses)/n,
                delta95=discordant_interval(gains, losses, n))
