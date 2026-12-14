"""Published fabric measurements used as a physical reference (no fabric was measured by this
project).  Every number below was typed from the named publication as read on 2026-12-13
through a web fetch of the publisher's HTML page (two reads, identical values); none was
measured, fitted or adjusted here.

Source A (drape + mechanics for the same nine woven fabrics):
    Petrak, S.; Mahnic Naglic, M.; Rogale, D.; Gersak, J. (2021).  Analysis of Polygonal
    Computer Model Parameters and Influence on Fabric Drape Simulation.  Materials 14(21), 6259.
    https://doi.org/10.3390/ma14216259   (open access, CC BY)   https://www.mdpi.com/1996-1944/14/21/6259
    Table 1: composition, weave, fabric weight [g/m2] (ISO 3801).
    Table 2: FAST system: extensibility E100 [%] at 100 N/m (warp 1, weft 2), bending rigidity
             B [uN m] (warp, weft), shear rigidity G [N/m], surface thickness ST [mm];
             KES system: EM [%], B [cN cm2/cm], G [cN/(cm deg)], T0 [mm].
    Table 3: drape coefficient Kd measured on a Cusick drape meter, 30 cm circular samples,
             supporting disc radius 90 mm, mean of five samples,
             Kd = (A - pi R1^2) / (pi (R2^2 - R1^2))  (the paper's Eq. 4).
    Not reported by the source: number of folds per fabric, friction, scatter of Kd, the
    standard followed for the drape test, the FAST bending formula.  The KES weft bending values
    printed for F6 and F7 (0.3980, 0.4440 cN cm) are ten times their neighbours and are not used.

Source B (areal density of cotton terry towels only):
    Sekerden, F. (2012).  Effect of Pile Yarn Type on Absorbency, Stiffness, and Abrasion
    Resistance of Bamboo/Cotton and Cotton Terry Towels.  Wood and Fiber Science 44(2), 189-195.
    https://wfs.swst.org/index.php/wfs/article/viewFile/335/335
    Table 3: mass per unit area of six 100 % cotton terry towels (pile height 5.4 - 9.0 mm).
    Stiffness (Shirley cantilever tester) is given only as a figure and a regression whose
    units could not be recovered from the text: not used numerically.

FAST conventions (CSIRO FAST-2 bending meter, a cantilever instrument): B = W c^3 * 9.81e-6
[uN m] with W in g/m2 and c in mm, i.e. exactly B = rho g c^3 of `material.py`.
E100 is the extension at 100 N/m, so 100 / (E100 / 100) [N/m] is the secant membrane stiffness
at that load.
"""
import math
from dataclasses import dataclass

G_ACC = 9.81


@dataclass(frozen=True)
class Measured:
    code: str
    composition: str
    weave: str
    weight: float          # g/m2
    e100: tuple            # (warp, weft) extension at 100 N/m [%]           (FAST)
    bend: tuple            # (warp, weft) bending rigidity [uN m]            (FAST)
    shear: float           # shear rigidity [N/m]                            (FAST)
    st: float              # surface thickness [mm]                          (FAST)
    kes_bend: tuple        # (warp, weft) bending rigidity [cN cm2/cm]       (KES-FB2)
    kes_t0: float          # thickness at 0.5 gf/cm2 [mm]                    (KES-FB3)
    drape: float           # measured drape coefficient Kd (Cusick, 30 cm sample, 18 cm disc)

    @property
    def rho(self):
        return self.weight * 1e-3

    def bending_length(self, k):
        """Peirce bending length [m] in direction k (0 warp, 1 weft) from the FAST rigidity."""
        return (self.bend[k] * 1e-6 / (self.rho * G_ACC)) ** (1. / 3.)

    def stiffness(self, k):
        """Secant membrane stiffness [N/m] at 100 N/m in direction k."""
        return 100. / (self.e100[k] / 100.)


PETRAK_2021 = {m.code: m for m in (
    Measured("F1", "100% polyester", "twill 3/1", 135.2, (1.1, 3.9), (4.5, 1.9), 23., .060, (.0195, .0061), .405, .222),
    Measured("F2", "100% polyester", "plain 1/1", 83.7, (1.6, 18.0), (2.1, 1.1), 16., .080, (.0085, .0033), .356, .227),
    Measured("F3", "63% polyester, 23% viscose, 4% elastane", "twill 2/1", 286.1, (11.9, 11.7), (7.7, 6.3), 27., .174,
             (.0297, .0240), .900, .285),
    Measured("F4", "100% wool", "plain 1/1", 161.8, (1.4, 4.9), (7.6, 3.9), 33., .082, (.0324, .0161), .439, .319),
    Measured("F5", "75% wool, 15% polyester, 10% elastane", "twill 2/1", 178.7, (4.9, 5.9), (5.7, 5.3), 24., .086,
             (.0214, .0200), .539, .348),
    Measured("F6", "100% polyester", "plain 1/1", 159.8, (6.5, 5.1), (9.1, 9.3), 24., .096, (.0362, .3980), .600, .403),
    Measured("F7", "97% polyester, 3% elastane", "plain 1/1", 178.1, (3.2, 3.4), (11.9, 9.8), 38., .072,
             (.0532, .4440), .510, .442),
    Measured("F8", "65% cotton, 31% polyester, 4% elastane", "twill 2/1", 253.4, (1.6, 10.6), (32.1, 10.3), 60., .225,
             (.0743, .0370), .980, .548),
    Measured("F9", "65% polyester, 35% viscose", "plain 1/1", 366.8, (1.5, 2.8), (94.3, 23.4), 67., .960,
             (.3354, .0989), 2.420, .647),
)}

CUSICK_SAMPLE_RADIUS = .150     # m (30 cm sample, source A)
CUSICK_DISC_RADIUS = .090       # m (R1 = 90 mm, source A)

# Sekerden 2012, Table 3: mass per unit area of 100 % cotton terry towels [g/m2]
TERRY_COTTON_MASS = dict(C1=417.1, C2=439.1, C3=459.1, C4=506.5, C5=549.4, C6=574.9)


def ortho(code, poisson=0.):
    """`ipn.Ortho` description of a source-A fabric from its own FAST measurements: warp = u.

    C11, C22 = secant stiffness at 100 N/m; G = FAST shear rigidity; C12 = poisson * sqrt(C11 C22)
    (the source gives no Poisson ratio; 0 is the default and is an assumption); bending rigidity
    per direction for the hinge lattice (see ipn.hex0_bend_scale)."""
    from .ipn import Ortho
    m = PETRAK_2021[code]
    c11, c22 = m.stiffness(0), m.stiffness(1)
    return Ortho(code, m.rho, c11, c22, poisson * math.sqrt(c11 * c22), m.shear, m.bend[0] * 1e-6)


def default_fabric_check():
    """Where the round-1 default fabric (rho 0.20 kg/m2, c 22 mm, Y 3000 N/m, nu 0.3) sits among
    the published values.  Returns a dict of comparisons (used in the notes and the tests)."""
    from .material import COTTON
    rows = []
    for m in PETRAK_2021.values():
        rows.append(dict(code=m.code, weight=m.weight, c_warp_mm=m.bending_length(0) * 1e3,
                         c_weft_mm=m.bending_length(1) * 1e3, Y_warp=m.stiffness(0), Y_weft=m.stiffness(1),
                         Y_geo=math.sqrt(m.stiffness(0) * m.stiffness(1)), shear=m.shear))
    cs = sorted(r[k] for r in rows for k in ("c_warp_mm", "c_weft_mm"))
    ys = sorted(r[k] for r in rows for k in ("Y_warp", "Y_weft"))
    ws = sorted(r["weight"] for r in rows)
    towel = sorted(TERRY_COTTON_MASS.values())
    shear_default = COTTON.Y / (2. * (1. + COTTON.nu))
    return dict(rows=rows, c_range_mm=(cs[0], cs[-1]), c_median_mm=cs[len(cs) // 2],
                Y_range=(ys[0], ys[-1]), Y_median=ys[len(ys) // 2], weight_range=(ws[0], ws[-1]),
                terry_weight_range=(towel[0], towel[-1]), default=dict(rho=COTTON.rho, c_mm=COTTON.bend_length * 1e3,
                                                                      Y=COTTON.Y, shear=shear_default,
                                                                      B_uNm=COTTON.B * 1e6),
                shear_range=(min(r["shear"] for r in rows), max(r["shear"] for r in rows)),
                shear_ratio_default_over_max=shear_default / max(r["shear"] for r in rows))
