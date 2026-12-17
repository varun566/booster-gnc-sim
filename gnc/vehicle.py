from dataclasses import dataclass

import numpy as np

from .constants import G0, P0_SEA_LEVEL

# ILLUSTRATIVE drag curve for a blunt cylinder: (Mach, Cd). It has the usual transonic
# peak near Mach 1.1. It was made up for this project and describes no real vehicle.
ILLUSTRATIVE_CD_TABLE = (
    (0.0, 0.6, 0.8, 1.0, 1.1, 1.3, 1.7, 2.5, 4.0, 8.0),
    (0.40, 0.42, 0.50, 0.75, 0.82, 0.76, 0.62, 0.50, 0.42, 0.38),
)


@dataclass(frozen=True)
class Vehicle:
    """Point-mass vehicle for 3-DOF studies. Values are illustrative, not any real vehicle.

    `thrust_max`, `thrust_min` and `isp` are sea-level (planning) values. If `isp_vac`
    is None the engine has constant Isp. If `cd_table` is None the drag coefficient is `cd`.
    """
    thrust_max: float = 600e3    # N
    thrust_min: float = 180e3    # N (deep throttle limit)
    isp: float = 282.0           # s
    m_dry: float = 20_000.0      # kg (25 t at burn start leaves 5 t propellant)
    cd: float = 1.0              # drag coefficient, booster falling engines-first
    area: float = 10.5           # m^2 reference area
    max_tilt_deg: float = 25.0   # thrust vector tilt limit from vertical during landing
    isp_vac: float | None = None         # s, vacuum Isp (None: constant Isp model)
    exit_area: float = 0.0               # m^2, total nozzle exit area of the running engines
    mdot_max: float | None = None        # kg/s, full-throttle mass flow (None: from thrust_max)
    cd_table: tuple[tuple[float, ...], tuple[float, ...]] | None = None   # (Mach, Cd)

    def mass_flow(self, thrust: float, pressure: float = 0.0) -> float:
        """Propellant flow in kg/s needed to deliver `thrust` (N) at ambient `pressure` (Pa)."""
        if thrust <= 0.0:
            return 0.0                   # engine off
        isp_vac = self.isp if self.isp_vac is None else self.isp_vac
        # nozzle thrust equation solved for flow: mdot = (T + p_ambient * A_exit) / (Isp_vac * g0)
        return (thrust + pressure * self.exit_area) / (isp_vac * G0)

    def full_thrust(self, pressure: float = 0.0) -> float:
        """Full-throttle thrust in N at ambient `pressure` (Pa)."""
        isp_vac = self.isp if self.isp_vac is None else self.isp_vac
        mdot = self.mdot_max
        if mdot is None:
            mdot = self.mass_flow(self.thrust_max, P0_SEA_LEVEL)
        # nozzle thrust equation: T = mdot * Isp_vac * g0 - p_ambient * A_exit
        return mdot * isp_vac * G0 - pressure * self.exit_area

    def drag_coefficient(self, mach: float) -> float:
        """Cd at this Mach number. np.interp holds the end values outside the table."""
        if self.cd_table is None:
            return self.cd
        return float(np.interp(mach, self.cd_table[0], self.cd_table[1]))
