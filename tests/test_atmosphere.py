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
