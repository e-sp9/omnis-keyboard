from dataclasses import dataclass
from math import asin

import numpy as np
import shapely as sh

from iris import R, er, et, leaf, tooth
from shape_base import x, y
from zdrive import H, L, cf


# rigid pad; [Z displacement at R, slope dZ/du, twist dZ/dv]
@dataclass(frozen=True)
class Spec:
    E: float = 2680
    h: float = 1.2
    w: float = 6.4
    gap: float = 0.4
    rise: float = 1.0
    depth: float = 1.2
    radius: float = 7.05
    dish: float = 0.84
    wear: float = 0.0

    def __post_init__(self):
        EI = self.E * self.w * self.h**3 / 12
        GJ = self.E / 2.70 * self.w * self.h**3 / 3 * (1 - 0.63 * self.h / self.w)
        C11 = cf / EI
        C12 = H * (2 * L - H) / 2 / EI
        C22 = H / EI
        object.__setattr__(self, "EI", EI)
        object.__setattr__(self, "GJ", GJ)
        object.__setattr__(self, "C", np.array([[C11, C12, 0], [C12, C22, 0], [0, 0, H / GJ]]))
        r = np.sqrt(self.radius**2 - (self.radius - self.dish) ** 2) - 0.25
        object.__setattr__(self, "slope", np.tan(asin(r / self.radius)))


nom = Spec()
weak = Spec(1345, 1.0, 6.1, 0.80, 1.0, 1.2, 7.05, 0.64, 0.05)
strong = Spec(3200, 1.4, 6.7, 0.0, 1.0, 1.0, 7.05, 1.04)
sections = (sh.get_coordinates(leaf.convex_hull) - [x, y]) @ np.array([er, et]).T
sections = sections[sections[:, 0] > 19.6 - 1e-5]
support = np.c_[np.ones(len(sections)), sections[:, 0] - R, sections[:, 1]]
uv = (sh.get_coordinates(tooth) - [x, y]) @ np.array([er, et]).T
edge = np.c_[np.ones(len(uv)), uv[:, 0] - R, uv[:, 1]]
