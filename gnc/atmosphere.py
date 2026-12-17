"""U.S. Standard Atmosphere 1976, 0 to 86 km (geometric altitude).

Seven layers defined in geopotential altitude. Above 86 km density is treated
as zero, which is fine for ascent and landing studies in this prototype.
"""
import math

from .constants import G0, GAMMA_AIR

R_AIR = 287.05287        # J/(kg K)
R0_GEOPOT = 6356766.0    # m, radius used for geopotential conversion
H_TOP = 86_000.0         # m, geometric altitude where the model ends
_H_BASE = [0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0]
_LAPSE = [-0.0065, 0.0, 0.001, 0.0028, 0.0, -0.0028, -0.002]   # K/m

# Precompute base temperature and pressure for every layer.
_T_BASE = [288.15]
_P_BASE = [101325.0]
for i, L in enumerate(_LAPSE):
    dh = _H_BASE[i + 1] - _H_BASE[i]
    T0, P0 = _T_BASE[-1], _P_BASE[-1]
    T1 = T0 + L * dh
    if L == 0.0:
        P1 = P0 * math.exp(-G0 * dh / (R_AIR * T0))
    else:
        P1 = P0 * (T1 / T0) ** (-G0 / (R_AIR * L))
    _T_BASE.append(T1)
    _P_BASE.append(P1)


def atmosphere(h_geometric: float):
    """Return (temperature K, pressure Pa, density kg/m^3) at geometric altitude h."""
    if h_geometric < 0.0:
        h_geometric = 0.0
    H = R0_GEOPOT * h_geometric / (R0_GEOPOT + h_geometric)   # geopotential altitude
    if h_geometric > H_TOP:
        return _T_BASE[-1], 0.0, 0.0
    i = max(k for k in range(len(_LAPSE)) if _H_BASE[k] <= H)
    L, T0, P0 = _LAPSE[i], _T_BASE[i], _P_BASE[i]
    dh = H - _H_BASE[i]
    T = T0 + L * dh                                            # linear lapse in the layer
    if L == 0.0:
        P = P0 * math.exp(-G0 * dh / (R_AIR * T0))             # hydrostatic, isothermal layer
    else:
        P = P0 * (T / T0) ** (-G0 / (R_AIR * L))               # hydrostatic, constant lapse
    return T, P, P / (R_AIR * T)                               # ideal gas law


def density(h_geometric: float) -> float:
    return atmosphere(h_geometric)[2]


def speed_of_sound(h_geometric: float) -> float:
    """Speed of sound in m/s: a = sqrt(gamma * R * T)."""
    return math.sqrt(GAMMA_AIR * R_AIR * atmosphere(h_geometric)[0])
