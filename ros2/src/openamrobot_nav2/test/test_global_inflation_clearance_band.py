# SPDX-License-Identifier: MIT
"""The global plan needs a cost band beyond the footprint's inscribed radius (#188).

With an inflation radius of 0.35 m against an inscribed radius of 0.30 m the band was
0.05 m, and the robot passed a cart at 0.019 to 0.037 m in simulation
(openamrobot_clearance_trials). The clearance target of the trials is 0.10 m; the band
has to be wider than that or the planner cannot prefer it. This is a configuration
check, not evidence of clearance: the measurement is the clearance-trials workflow.

The 0.30 m is Nav2's own inscribed radius, padded by its default footprint_padding
(0.01 m, not set anywhere in this repo) - confirmed live in nav-status-tests CI
("the computed inscribed radius (0.300)"), and it is the number Nav2 itself compares
inflation_radius against. The bare polygon's own raw geometric inscribed radius
(unpadded) is 0.29 m - checked 8 Dec 2026, Om's question on #49. Both are correct;
this test matches the padded one since that is what Nav2 actually uses.
"""
import math
import os

import pytest
import yaml

PARAMS = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "nav2_params.yaml")
CLEARANCE_TARGET = 0.10
# Costmap2DROS default for footprint_padding. Used only when nav2_params.yaml does not set it.
NAV2_DEFAULT_FOOTPRINT_PADDING_M = 0.01


def _pad(points, padding):
    """Pad as Nav2 does (padFootprint): move each point out by the padding in x and in y."""
    def out(v):
        return v + math.copysign(padding, v) if v else v
    return [(out(x), out(y)) for x, y in points]


def _inscribed_radius(points, padding):
    """Inscribed radius of the padded footprint, the value Nav2 compares inflation_radius with."""
    padded = _pad(points, padding)
    best = math.inf
    n = len(padded)
    for i in range(n):
        (ax, ay), (bx, by) = padded[i], padded[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, -(ax * dx + ay * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(ax + t * dx, ay + t * dy))
    return best


def _global():
    with open(PARAMS, encoding="utf-8") as f:
        return yaml.safe_load(f)["global_costmap"]["global_costmap"]["ros__parameters"]


def test_global_inflation_band_is_wider_than_the_clearance_target():
    params = _global()
    padding = params.get("footprint_padding", NAV2_DEFAULT_FOOTPRINT_PADDING_M)
    inscribed = _inscribed_radius(yaml.safe_load(params["footprint"]), padding)
    band = params["inflation_layer"]["inflation_radius"] - inscribed
    assert band >= 2.0 * CLEARANCE_TARGET, (
        f"cost band {band:.3f} m beyond the inscribed radius {inscribed:.3f} m")


def test_the_padded_inscribed_radius_is_the_one_nav2_logs():
    """0.29 m for the bare polygon, 0.30 m with the default padding (Nav2 logs 0.300)."""
    points = yaml.safe_load(_global()["footprint"])
    assert _inscribed_radius(points, 0.0) == pytest.approx(0.29)
    assert _inscribed_radius(points, NAV2_DEFAULT_FOOTPRINT_PADDING_M) == pytest.approx(0.30)


def test_padding_moves_each_point_out_in_x_and_y():
    """A corner moves diagonally, so this is not the bare radius plus the padding."""
    assert _pad([(0.3, 0.2), (-0.3, 0.0)], 0.01) == [
        pytest.approx((0.31, 0.21)), pytest.approx((-0.31, 0.0))]
    diamond = [(0.3, 0.0), (0.0, 0.3), (-0.3, 0.0), (0.0, -0.3)]
    assert _inscribed_radius(diamond, 0.01) == pytest.approx(0.31 / math.sqrt(2.0))
    assert _inscribed_radius(diamond, 0.0) + 0.01 > _inscribed_radius(diamond, 0.01) + 0.002


def test_cost_at_the_clearance_target_is_a_real_cost():
    """At 0.10 m beyond the inscribed radius the cost must still be well above free."""
    layer = _global()["inflation_layer"]
    cost = 252.0 * math.exp(-layer["cost_scaling_factor"] * CLEARANCE_TARGET)
    assert cost >= 150.0, cost
