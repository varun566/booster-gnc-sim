from dataclasses import dataclass


@dataclass(frozen=True)
class Vehicle:
    """Point-mass vehicle for 3-DOF studies. Values are illustrative, not any real vehicle."""
    thrust_max: float = 600e3    # N
    thrust_min: float = 180e3    # N (deep throttle limit)
    isp: float = 282.0           # s
    m_dry: float = 20_000.0      # kg (25 t at burn start leaves 5 t propellant)
    cd: float = 1.0              # drag coefficient, booster falling engines-first
    area: float = 10.5           # m^2 reference area
    max_tilt_deg: float = 25.0   # thrust vector tilt limit from vertical during landing
