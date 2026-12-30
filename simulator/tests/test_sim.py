"""
Closed-loop tests of the C++ controller in simulation (no GUI).

    python tests/test_sim.py          (or: python -m pytest tests/test_sim.py)
"""

import math
import sys
from pathlib import Path

# The simulator's own files are one folder up.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot_lib import STATE_BALANCING
from simulation import Simulation

STATE_WAITING = 1


def make_sim(seed=1):
    sim = Simulation(seed=seed)
    sim.reset()
    return sim


def run_for(sim, seconds, callback=None):
    """Tick the simulation for `seconds`; optionally call callback(sim, tel)."""
    end = sim.time + seconds
    tel = None
    while sim.time < end:
        tel = sim.tick()
        if callback:
            callback(sim, tel)
    return tel


def release(sim):
    """Run until the controller has calibrated, armed, and been let go."""
    run_for(sim, 0.0)
    while sim.held:
        sim.tick()
        assert sim.time < 5.0, "controller never armed"


def true_tilt_deg(sim):
    return math.degrees(sim.physics.theta)


# ---------------------------------------------------------------------------

def test_sign_conventions():
    """Forward tilt must read as a positive angle."""
    sim = Simulation(seed=1, initial_tilt_deg=4.0)
    sim.sensors.enabled = False
    sim.reset()
    tel = run_for(sim, 1.2)  # calibrated, still held
    assert sim.held
    assert abs(tel.angleDeg - 4.0) < 0.2, tel.angleDeg


def test_calibrates_then_arms():
    sim = make_sim()
    tel = run_for(sim, 0.5)
    assert tel.state == 0 and sim.controller.motor_pwm() == (0.0, 0.0)
    release(sim)
    assert sim.controller.telemetry().state == STATE_BALANCING
    # 1 s calibration + 0.5 s held upright
    assert 1.4 < sim.time < 1.7, sim.time


def test_balances_for_20_seconds():
    sim = make_sim()
    release(sim)
    worst = [0.0]

    def check(s, tel):
        if s.time > 5.0:
            worst[0] = max(worst[0], abs(true_tilt_deg(s)))

    run_for(sim, 20.0, check)
    assert not sim.physics.fallen
    assert worst[0] < 2.0, f"wobbles too much: {worst[0]:.2f} deg"


def test_no_motor_chatter():
    """Duty must not flip sign every tick (too much Kd for the 5 ms loop).
    The robot can still look balanced while chattering."""
    import statistics
    sim = make_sim()
    release(sim)
    duties = []
    run_for(sim, 3.0)
    run_for(sim, 2.0, lambda s, _t: duties.append(s.duty))
    sim.controller.set_target_speed(0.3)
    run_for(sim, 3.0)
    run_for(sim, 2.0, lambda s, _t: duties.append(s.duty))
    jumps = [abs(b - a) for a, b in zip(duties, duties[1:])]
    assert statistics.mean(jumps) < 0.05, f"duty chatters: mean jump {statistics.mean(jumps):.3f}"


def test_recovers_from_push_and_returns_home():
    sim = make_sim()
    release(sim)
    run_for(sim, 4.0)
    x_before = sim.physics.x
    sim.push(3.0)
    run_for(sim, 1.0)
    assert not sim.physics.fallen
    run_for(sim, 6.0)
    assert abs(true_tilt_deg(sim)) < 2.0, f"still tilted {true_tilt_deg(sim):.2f} deg"
    assert abs(sim.physics.x - x_before) < 0.1, "didn't return to its spot"


def test_safety_cutoff_on_big_push():
    sim = make_sim()
    release(sim)
    run_for(sim, 2.0)
    sim.push(15.0)  # unrecoverable
    run_for(sim, 2.0)
    tel = sim.controller.telemetry()
    assert tel.safetyTrips == 1
    assert tel.state == STATE_WAITING
    assert sim.controller.motor_pwm() == (0.0, 0.0), "motors must be off after a fall"


def test_imu_failure_stops_motors():
    sim = make_sim()
    release(sim)
    run_for(sim, 2.0)
    sim.imu_fault = True
    sim.tick()
    assert sim.controller.motor_pwm() == (0.0, 0.0)
    assert sim.controller.telemetry().state == STATE_WAITING


def test_firmware_config_matches_robot():
    """config.h must agree with the robot specs in physics.py."""
    sim = make_sim()
    c, p = sim.controller, sim.params
    assert c.encoder_counts_per_rev == p.encoder_counts_per_rev, (
        f"config.h says {c.encoder_counts_per_rev} counts/rev, "
        f"motor spec says {p.encoder_counts_per_rev}")
    assert abs(c.wheel_radius - p.wheel_radius) < 1e-6, "wheel radius mismatch"


def test_drives_at_target_speed():
    sim = make_sim()
    release(sim)
    run_for(sim, 3.0)
    sim.controller.set_target_speed(0.3)
    run_for(sim, 5.0)
    assert not sim.physics.fallen
    measured = sim.controller.telemetry().wheelSpeedMps
    assert abs(measured - sim.physics.x_dot) < 0.03, (measured, sim.physics.x_dot)
    assert abs(sim.physics.x_dot - 0.3) < 0.05, sim.physics.x_dot


def test_no_speed_loop_means_drift():
    """Angle loop alone: the IMU mounting offset makes the robot roll away."""
    sim = make_sim()
    sim.controller.set_speed_gains(0.0, 0.0, 0.0)
    release(sim)
    run_for(sim, 5.0)
    assert abs(sim.physics.x) > 0.5 or sim.physics.fallen


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in sorted(globals().items())
             if name.startswith("test_") and callable(fn)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS  {name}")
        except AssertionError as err:
            failed += 1
            print(f"FAIL  {name}: {err}")
    print(f"\n{len(tests) - failed}/{len(tests)} passed")
    raise SystemExit(1 if failed else 0)
