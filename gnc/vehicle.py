from dataclasses import dataclass

import numpy as np

from .constants import G0, P0_SEA_LEVEL

CdTable = tuple[tuple[float, ...], tuple[float, ...]]     # (Mach values, Cd values)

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
    cd_table: CdTable | None = None   # (Mach, Cd)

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

# ILLUSTRATIVE drag curve for a booster falling engines-first, which is blunter: (Mach, Cd).
ILLUSTRATIVE_CD_ENTRY_TABLE = (
    (0.0, 0.6, 0.8, 1.0, 1.1, 1.3, 1.7, 2.5, 4.0, 8.0),
    (0.85, 0.90, 1.05, 1.35, 1.45, 1.40, 1.30, 1.20, 1.15, 1.10),
)


def engine_cluster(n_engines: int, m_dry: float, cd_table: CdTable, thrust_sl: float = 1.2e6,
                   isp_sl: float = 280.0, isp_vac: float = 310.0, min_throttle: float = 0.25,
                   area: float = 10.5) -> Vehicle:
    """Vehicle with `n_engines` identical illustrative engines running."""
    # Same mass flow at sea level and in vacuum gives p0 * A_exit = T_sl * (Isp_vac / Isp_sl - 1).
    exit_area = thrust_sl * (isp_vac / isp_sl - 1.0) / P0_SEA_LEVEL
    return Vehicle(thrust_max=n_engines * thrust_sl, thrust_min=min_throttle * n_engines * thrust_sl,
                   isp=isp_sl, isp_vac=isp_vac, exit_area=n_engines * exit_area,
                   mdot_max=n_engines * thrust_sl / (isp_sl * G0), m_dry=m_dry, area=area,
                   cd_table=cd_table)
