"""Offboard lifecycle decisions with a fake clock (no ROS)."""
import numpy as np

from mpc_quad.lifecycle import CUT_S, DISARM_WAIT_S, HOVER_S, READY_S, Lifecycle


def odom(L, t, z=0.0, rc=0):
    return L.on_odom(t, t, rc, z)  # wall clock = odometry clock


def flying(t0=100.0):
    L = Lifecycle()
    L.update_live(t0, True, True)
    odom(L, t0)
    assert odom(L, t0 + 0.1, z=1.0)
    return L


def test_readiness_restarts_on_reset_counter_change():
    L = Lifecycle()
    L.on_lpos(True)
    odom(L, 0.0)
    odom(L, READY_S + 1)
    assert L.ready()
    odom(L, READY_S + 2, rc=1)  # EKF reset
    assert not L.ready()
    odom(L, 2 * READY_S + 1.9, rc=1)
    assert not L.ready()
    odom(L, 2 * READY_S + 2.1, rc=1)
    assert L.ready()
    L.on_lpos(False)
    assert not L.ready()


def test_liftoff_watchdog():
    L = Lifecycle()
    L.update_live(50.0, True, True)
    odom(L, 55.0, z=0.1)
    assert L.watchdog(59.9) is None
    assert "lift-off" in L.watchdog(60.1)


def test_odometry_loss_watchdog():
    L = flying()
    odom(L, 105.0, z=1.0)
    assert L.watchdog(105.9) is None
    assert "odometry" in L.watchdog(106.1)


def test_descent_touchdown_cut_disarm():
    L = flying()
    odom(L, 120.0, z=1.0)
    L.start_descent([0, 0, 1.0])
    odom(L, 121.0, z=0.5)
    assert np.isclose(L.descent_window(2, 0.5, 0)[:, 2], [0.5, 0.25, 0.0]).all()  # ramp, floored at 0
    assert L.descent_check(0.5, -0.5) is None and not L.cut
    odom(L, 122.5, z=0.05)
    assert "touchdown" in L.descent_check(0.05, -0.1) and L.cut
    assert L.cut_action() is None
    odom(L, 122.5 + CUT_S, z=0.0)
    assert L.cut_action() == "disarm"
    odom(L, 122.5 + CUT_S + DISARM_WAIT_S, z=0.0)
    assert L.cut_action() == "force"


def test_descent_timeout_cuts_only_when_low():
    L = flying()
    odom(L, 200.0, z=3.0)
    L.start_descent([0, 0, 3.0])
    odom(L, 200.0 + 3.0 / 0.5 + 10.1, z=2.0)  # past nominal, still high
    assert "not cutting" in L.descent_check(2.0, -0.2) and not L.cut
    assert L.descent_check(2.0, -0.2) is None  # warned once
    odom(L, 200.0 + 3.0 / 0.5 + 11.0, z=0.4)
    assert "timeout" in L.descent_check(0.4, -0.2) and L.cut and L.disarm_path == "timeout"
    L2 = flying()
    odom(L2, 200.0, z=3.0)
    L2.start_descent([0, 0, 3.0])
    odom(L2, 200.0 + 3.0 / 0.5 + 10.0 + 41.0, z=2.0)  # stuck: hard timeout
    assert L2.descent_check(2.0, 0.0) and L2.cut


def test_hover_then_trajectory():
    L = flying()
    odom(L, 110.0, z=1.0)
    assert L.hovering([1, 2, 3])
    odom(L, 110.0 + HOVER_S - 0.1, z=1.0)
    assert L.hovering([9, 9, 9])  # hold point fixed by the first call
    assert np.allclose(L.hover_window(1, 0.3)[0], [1, 2, 3, 0, 0, 0, 0.3])
    odom(L, 110.0 + HOVER_S + 0.1, z=1.0)
    assert not L.hovering([9, 9, 9])


def test_timestamp_jump_guard():
    L = Lifecycle()
    assert L.accept_ts(10_000_000) and L.accept_ts(10_008_000)
    assert not L.accept_ts(30_000_000) and L.accept_ts(10_016_000)  # isolated forward jump dropped
    assert not L.accept_ts(30_000_000) and not L.accept_ts(30_008_000) and L.accept_ts(30_016_000)  # real jump
    assert L.shift_us == 30_016_000 - 10_016_000
    assert not L.accept_ts(5_000_000) and L.accept_ts(30_024_000)  # isolated backward sample dropped
