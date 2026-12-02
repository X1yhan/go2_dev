"""Tool geometry and aperture mapping. Profiles describe simulation approximations.

Aperture is the distance between inner finger faces, in metres. Each joint
moves one finger; it is never the total aperture. Real hardware requires a
separate calibrated driver, not these prismatic joints.
"""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class GripperProfile:
    minimum_gap: float
    maximum_gap: float
    tcp_offset: float
    body_mass: float
    finger_length: float = .12

    @property
    def travel(self):
        return (self.maximum_gap - self.minimum_gap) / 2

    def joint_position(self, aperture):
        if not math.isfinite(aperture) or not self.minimum_gap <= aperture <= self.maximum_gap:
            raise ValueError('aperture outside gripper profile')
        return (aperture - self.minimum_gap) / 2

    def aperture(self, q):
        if not math.isfinite(q) or not -.0001 <= q <= self.travel + .0001:
            raise ValueError('finger joint outside gripper profile')
        return self.minimum_gap + 2 * min(self.travel, max(0., q))

# Legacy simplified AG95: preserved for existing launch files. It was not a
# dimensional replica of AG95; the explicit legacy name makes that visible.
PROFILES = {
    'legacy': GripperProfile(.018, .218, .17, .15),
    # Generic parallel tool sized for 70 mm cubes; 85 mm aperture is a design
    # choice, not a claim that this is a vendor CAD model.
    'parallel_85': GripperProfile(.006, .085, .17, .8),
}
