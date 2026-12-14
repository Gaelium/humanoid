"""Fabric parameters and their mapping to solver coefficients.

Conventions (SI units throughout):

* areal density ``rho`` [kg/m2]
* bending rigidity per unit width ``B`` [N m]  (moment per unit width per unit curvature)
* Peirce bending length ``c`` [m]:  B = rho * g * c**3   (Peirce 1930, G = w c^3 with w the
  weight per unit area).  This is the only definition of "bending length" used in this line.
* membrane tensile stiffness ``Y`` [N/m] (force per unit width per unit strain, = E * thickness)
  and Poisson ratio ``nu``; plane-stress 2D Lame coefficients

      mu  = Y / (2 (1 + nu))            (shear stiffness, N/m)
      lam = Y nu / (1 - nu**2)          (N/m)

  Newton's VBD membrane is a stable Neo-Hookean energy
  psi = mu/2 (I_c - 2) + (lam + mu)/2 (J - alpha)^2 whose small-strain limit is 2D linear
  elasticity with exactly these (mu, lam): tri_ke = mu, tri_ka = lam.
  (checked analytically: d2psi/de1^2 = 2 mu + lam, d2psi/de1 de2 = lam, shear modulus mu.)

* hinge bending (Newton VBD, XPBD): E = 1/2 * edge_ke * L_e * (theta - theta0)^2 with L_e the
  hinge edge length.  Matching 1/2 B kappa^2 per unit area for a cylinder whose axis is parallel
  to the hinge needs  edge_ke = B / h_e  with h_e = (A1 + A2) / L_e the mean height of the two
  incident triangles over the hinge.  `mesh.hinge_weights` returns 1 / h_e per edge.  A hinge on
  a clamp line (both edge vertices held) has half of its strip inside the clamp, so its
  stiffness must be doubled, otherwise the clamped edge converges only first order in pitch
  (see `elastica.hinge_chain`).

* quadratic bending (Newton Style3D, Bergou et al. 2006): E = 1/2 k x^T Q x with
  Q = 3 / (A0 + A1) w^T w built from cotangents, i.e. k/2 * integral of (Laplace-Beltrami x)^2,
  whose cylinder limit is k/2 kappa^2 per unit area:  k = B directly, no mesh factor.
"""
from dataclasses import dataclass, asdict

G = 9.81


@dataclass(frozen=True)
class Fabric:
    name: str
    rho: float        # kg/m2
    bend_length: float  # m (Peirce)
    Y: float          # N/m membrane tensile stiffness
    nu: float         # Poisson ratio
    thickness: float  # m, physical thickness used for contact offsets
    mu_table: float   # Coulomb coefficient against the table
    mu_self: float    # Coulomb coefficient cloth on cloth

    @property
    def B(self):
        return self.rho * G * self.bend_length ** 3

    @property
    def lame(self):
        mu = self.Y / (2. * (1. + self.nu))
        lam = self.Y * self.nu / (1. - self.nu ** 2)
        return mu, lam

    def describe(self):
        mu, lam = self.lame
        return dict(asdict(self), B=self.B, tri_ke=mu, tri_ka=lam,
                    wave_speed=(self.Y / self.rho) ** .5)


# Primary test fabric: cotton-like sheeting / light towel.
#   rho 0.20 kg/m2, Peirce bending length 22 mm  ->  B = 0.2 * 9.81 * 0.022^3 = 2.089e-5 N m.
#   Y = 3000 N/m: lower-load (crimp) region of woven cotton; KES-type secant stiffness at
#   490 N/m is 6e3 to 2e4 N/m, the baseline proxy was 1.8e3 N/m.  A stiff variant (1e4 N/m)
#   is used to expose the membrane/bending stiffness-ratio sensitivity of the solvers.
COTTON = Fabric("cotton", rho=.20, bend_length=.022, Y=3000., nu=.30, thickness=.0008,
                mu_table=.40, mu_self=.50)
COTTON_STIFF = Fabric("cotton_stiff", rho=.20, bend_length=.022, Y=10000., nu=.30,
                      thickness=.0008, mu_table=.40, mu_self=.50)
COTTON_SOFT = Fabric("cotton_soft", rho=.20, bend_length=.022, Y=1000., nu=.30,
                     thickness=.0008, mu_table=.40, mu_self=.50)

FABRICS = {f.name: f for f in (COTTON, COTTON_STIFF, COTTON_SOFT)}
