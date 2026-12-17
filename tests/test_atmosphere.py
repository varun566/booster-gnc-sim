import math

import pytest

from gnc.atmosphere import R0_GEOPOT, atmosphere

# USSA76 layer-base values in geopotential altitude: (H m, T K, P Pa, rho kg/m^3)
TABLE = [
    (0.0, 288.15, 101325.0, 1.22500),
    (11000.0, 216.65, 22632.06, 0.363918),
    (20000.0, 216.65, 5474.889, 0.0880348),
    (32000.0, 228.65, 868.0187, 0.0132250),
    (47000.0, 270.65, 110.9063, 0.00142753),
]


@pytest.mark.parametrize("H,T_ref,P_ref,rho_ref", TABLE)
def test_layer_bases_match_ussa76(H, T_ref, P_ref, rho_ref):
    h = R0_GEOPOT * H / (R0_GEOPOT - H)          # geopotential -> geometric
    T, P, rho = atmosphere(h)
    assert T == pytest.approx(T_ref, rel=1e-4)
    assert P == pytest.approx(P_ref, rel=1e-3)
    assert rho == pytest.approx(rho_ref, rel=1e-3)


def test_density_zero_above_86km():
    assert atmosphere(90_000.0)[2] == 0.0


# Published USSA76 table values at geometric altitude: (h m, T K, P Pa, rho kg/m^3).
PUBLISHED = [
    (1000.0, 281.651, 8.9876e4, 1.1117),
    (5000.0, 255.676, 5.4048e4, 0.73643),
    (10000.0, 223.252, 2.6500e4, 0.41351),
    (25000.0, 221.552, 2.5492e3, 0.040084),
    (40000.0, 250.350, 2.8714e2, 3.9957e-3),
    (60000.0, 247.021, 2.1958e1, 3.0968e-4),
    (80000.0, 198.639, 1.0524, 1.8458e-5),
]


@pytest.mark.parametrize("h,T_ref,P_ref,rho_ref", PUBLISHED)
def test_published_geometric_altitude_values(h, T_ref, P_ref, rho_ref):
    T, P, rho = atmosphere(h)
    assert T == pytest.approx(T_ref, rel=1e-4)
    assert P == pytest.approx(P_ref, rel=1e-3)
    assert rho == pytest.approx(rho_ref, rel=1e-3)


# Layer constants typed in from the standard (base H m, base T K, base P Pa, lapse K/m),
# so this check does not share the module's own precomputed table.
LAYERS = [(0.0, 288.15, 101325.0, -0.0065), (11000.0, 216.65, 22632.06, 0.0),
          (20000.0, 216.65, 5474.889, 0.001), (32000.0, 228.65, 868.0187, 0.0028),
          (47000.0, 270.65, 110.9063, 0.0), (51000.0, 270.65, 66.93887, -0.0028),
          (71000.0, 214.65, 3.956420, -0.002)]


@pytest.mark.parametrize("km", range(87))
def test_every_kilometre_matches_closed_form(km):
    h = 1000.0 * km
    H = 6356766.0 * h / (6356766.0 + h)
    Hb, Tb, Pb, lapse = [layer for layer in LAYERS if layer[0] <= H][-1]
    T = Tb + lapse * (H - Hb)
    if lapse:
        P = Pb * (Tb / T) ** (9.80665 / (287.05287 * lapse))
    else:
        P = Pb * math.exp(-9.80665 * (H - Hb) / (287.05287 * Tb))
    got = atmosphere(h)
    assert got[0] == pytest.approx(T, rel=1e-9)
    assert got[1] == pytest.approx(P, rel=1e-5)
    assert got[2] == pytest.approx(P / (287.05287 * T), rel=1e-5)
