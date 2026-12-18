import math

from lawnbot_nav.geofence_logic import BreachDetector
from lawnbot_nav.pure_pursuit import RUNNING, FollowerParams, Pose, WaypointFollowerCore
from lawnbot_nav.route_anchor import JUMP, KEEP, REANCHOR, reanchor_decision, transform_points
from lawnbot_nav.safety_logic import SafetyParams, SafetyState, apply_safety, geofence_blocks_motion


def test_transform_points_rotation_and_translation():
    pts = transform_points([(1.0, 0.0), (0.0, 2.0)], (10.0, 5.0, math.pi / 2))
    assert math.isclose(pts[0][0], 10.0, abs_tol=1e-9) and math.isclose(pts[0][1], 6.0)
    assert math.isclose(pts[1][0], 8.0) and math.isclose(pts[1][1], 5.0, abs_tol=1e-9)


def test_reanchor_decision_thresholds():
    cur = [(0.0, 0.0), (5.0, 0.0)]
    assert reanchor_decision(cur, [(0.0, 0.0), (5.05, 0.0)], 1, 0.15, 1.5)[0] == KEEP
    assert reanchor_decision(cur, [(0.0, 0.0), (5.5, 0.0)], 1, 0.15, 1.5)[0] == REANCHOR
    assert reanchor_decision(cur, [(0.0, 0.0), (8.0, 0.0)], 1, 0.15, 1.5)[0] == JUMP
    assert reanchor_decision(cur, [(0.0, 0.0)], 1, 0.15, 1.5)[0] == KEEP


def test_retarget_keeps_progress():
    core = WaypointFollowerCore(FollowerParams(waypoints=[], relative_to_start=False))
    core.set_route([(0.0, 0.0), (5.0, 0.0), (5.0, 1.0)])
    core.enable(Pose(0.0, 0.0, 0.0), 0.0)
    core.update(Pose(0.0, 0.0, 0.0), 0.1)
    assert core.state == RUNNING and core.k == 1
    assert core.retarget_route([(0.0, 0.3), (5.0, 0.3), (5.0, 1.3)], Pose(0.1, 0.0, 0.0))
    assert core.state == RUNNING and core.k == 1 and core.wps[1] == (5.0, 0.3)
    assert not core.retarget_route([(0.0, 0.0)], Pose(0.0, 0.0, 0.0))


def test_breach_needs_tolerance_and_count():
    b = BreachDetector(tolerance=1.0, count=3, clear_count=2)
    for _ in range(10):
        assert not b.update(-0.8)          # dentro del error del GPS: no frena
    assert not b.update(-1.2) and not b.update(-1.2)
    assert b.update(-1.2)                   # tercera lectura seguida
    assert b.update(float('nan'))           # sin dato no libera
    assert b.update(0.5) and not b.update(0.5)


def test_geofence_block_only_in_listed_auto_modes():
    assert geofence_blocks_motion({'geofence_breach'}, 'auto_parallel', True, ['auto_parallel'])
    assert not geofence_blocks_motion({'geofence_breach'}, 'auto_random', True, ['auto_parallel'])
    assert not geofence_blocks_motion({'geofence_breach'}, 'manual', True, ['manual'])
    assert not geofence_blocks_motion({'geofence_breach'}, 'auto_parallel', False, ['auto_parallel'])
    assert not geofence_blocks_motion(set(), 'auto_parallel', True, ['auto_parallel'])
    v, w, _ = apply_safety(0.5, 0.4, SafetyState(sonar_ranges=[1.5], geofence_block=True), SafetyParams())
    assert v == 0.0 and w == 0.0
