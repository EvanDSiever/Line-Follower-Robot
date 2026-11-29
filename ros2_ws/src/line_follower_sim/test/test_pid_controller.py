"""Unit tests for the PID controller, adaptive speed, and gap recovery logic."""

from line_follower_sim.pid_controller_node import LineFollowingController, PidConfig


def test_wait_line_stops_before_first_detection():
    ctrl = LineFollowingController(PidConfig())
    vx, wz, mode = ctrl.step(detected=False, error=0.0, dt=0.033)
    assert mode == 'WAIT_LINE'
    assert vx == 0.0 and wz == 0.0


def test_steering_sign_matches_rep103():
    ctrl = LineFollowingController(PidConfig(kp=2.0, ki=0.0, kd=0.0))
    # Line to the left (error < 0) -> positive angular.z (turn left)
    vx_l, wz_l, mode_l = ctrl.step(detected=True, error=-0.4, dt=0.033)
    assert mode_l == 'TRACK'
    assert wz_l > 0.5 and vx_l > 0.1

    ctrl.reset()
    # Line to the right (error > 0) -> negative angular.z (turn right)
    vx_r, wz_r, mode_r = ctrl.step(detected=True, error=0.4, dt=0.033)
    assert mode_r == 'TRACK'
    assert wz_r < -0.5 and vx_r > 0.1


def test_adaptive_speed_slows_on_large_error():
    ctrl = LineFollowingController(PidConfig(base_speed=0.34, min_speed=0.12, speed_error_gain=0.85))
    vx_straight, _, _ = ctrl.step(detected=True, error=0.02, dt=0.033)
    vx_corner, _, _ = ctrl.step(detected=True, error=0.90, dt=0.033)
    assert vx_straight > 0.30
    assert vx_corner == 0.12


def test_gap_coast_then_bounded_search_and_stop():
    cfg = PidConfig(gap_coast_time=0.50, search_timeout=0.50, gap_error_threshold=0.25)
    ctrl = LineFollowingController(cfg)
    # Enter gap while centered
    ctrl.step(detected=True, error=-0.05, dt=0.033)

    vx1, wz1, mode1 = ctrl.step(detected=False, error=0.0, dt=0.10)
    assert mode1 == 'GAP_COAST'
    assert vx1 == cfg.gap_coast_speed and wz1 == 0.0

    # Exceed gap_coast_time -> enter SEARCH turning toward last sign (-0.05 -> left +wz)
    for _ in range(5):
        vx2, wz2, mode2 = ctrl.step(detected=False, error=0.0, dt=0.10)
    assert mode2 == 'SEARCH'
    assert wz2 > 0.0

    # Exceed gap_coast_time + search_timeout -> STOP_LOST
    for _ in range(6):
        vx3, wz3, mode3 = ctrl.step(detected=False, error=0.0, dt=0.10)
    assert mode3 == 'STOP_LOST'
    assert vx3 == 0.0 and wz3 == 0.0
