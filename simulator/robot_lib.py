"""ctypes wrapper around the compiled C++ controller (firmware/sim/sim_bridge.cpp)."""

import ctypes
from dataclasses import dataclass

import build


# Mirrors of the C++ structs: field order and types must match.

class SimConstants(ctypes.Structure):          # sim_bridge.cpp
    _fields_ = [
        ("loopDt", ctypes.c_float),
        ("encoderCountsPerRev", ctypes.c_float),
        ("wheelRadiusM", ctypes.c_float),
        ("maxTiltDeg", ctypes.c_float),
    ]


class PidGains(ctypes.Structure):              # pid.h
    _fields_ = [
        ("kp", ctypes.c_float),
        ("ki", ctypes.c_float),
        ("kd", ctypes.c_float),
    ]


class ControllerTelemetry(ctypes.Structure):   # balance_controller.h
    _fields_ = [
        ("state", ctypes.c_int32),
        ("safetyTrips", ctypes.c_int32),
        ("angleDeg", ctypes.c_float),
        ("accelAngleDeg", ctypes.c_float),
        ("gyroRateDps", ctypes.c_float),
        ("targetAngleDeg", ctypes.c_float),
        ("wheelSpeedMps", ctypes.c_float),
        ("motorDuty", ctypes.c_float),
    ]


# ControllerState values
STATE_NAMES = {0: "CALIBRATING", 1: "WAITING FOR UPRIGHT", 2: "BALANCING"}
STATE_BALANCING = 2


@dataclass
class Gains:
    kp: float
    ki: float
    kd: float


class RobotController:
    """The C++ BalanceController. The library holds a single global
    controller, so only use one instance at a time."""

    def __init__(self):
        if build.needs_rebuild():
            build.build()
        self._lib = ctypes.CDLL(str(build.library_path()))
        self._declare_functions()
        self._lib.sim_init()

        constants = SimConstants()
        self._lib.sim_get_constants(ctypes.byref(constants))
        self.dt = constants.loopDt
        self.encoder_counts_per_rev = constants.encoderCountsPerRev
        self.wheel_radius = constants.wheelRadiusM
        self.max_tilt_deg = constants.maxTiltDeg

    def _declare_functions(self):
        lib = self._lib
        f, i32 = ctypes.c_float, ctypes.c_int32
        fp = ctypes.POINTER(ctypes.c_float)
        signatures = {
            "sim_get_constants":    ([ctypes.POINTER(SimConstants)], None),
            "sim_init":             ([], None),
            "sim_reset":            ([], None),
            "sim_set_imu":          ([f, f, f, f, f, f], None),
            "sim_set_imu_ok":       ([i32], None),
            "sim_set_encoders":     ([i32, i32], None),
            "sim_step":             ([], None),
            "sim_get_motor_pwm":    ([fp, fp], None),
            "sim_get_telemetry":    ([ctypes.POINTER(ControllerTelemetry)], None),
            "sim_set_angle_gains":  ([f, f, f], None),
            "sim_set_speed_gains":  ([f, f, f], None),
            "sim_get_angle_gains":  ([ctypes.POINTER(PidGains)], None),
            "sim_get_speed_gains":  ([ctypes.POINTER(PidGains)], None),
            "sim_set_filter_alpha": ([f], None),
            "sim_get_filter_alpha": ([], f),
            "sim_set_target_speed": ([f], None),
            "sim_start_measuring":  ([], None),
            "sim_is_measuring":     ([], i32),
            "sim_estimate_load":    ([fp, fp], i32),
            "sim_start_tuning":     ([], None),
            "sim_get_tuner":        ([fp, fp, ctypes.POINTER(i32)], None),
            "sim_network_gains":    ([f, f, ctypes.POINTER(PidGains), ctypes.POINTER(PidGains)], i32),
        }
        for name, (argtypes, restype) in signatures.items():
            func = getattr(lib, name)
            func.argtypes = argtypes
            func.restype = restype

    def reset(self):
        self._lib.sim_reset()

    def set_imu(self, accel_g, gyro_dps, ok=True):
        self._lib.sim_set_imu(*accel_g, *gyro_dps)
        self._lib.sim_set_imu_ok(1 if ok else 0)

    def set_encoders(self, left_counts, right_counts):
        self._lib.sim_set_encoders(int(left_counts), int(right_counts))

    def step(self):
        self._lib.sim_step()

    def motor_pwm(self):
        left, right = ctypes.c_float(), ctypes.c_float()
        self._lib.sim_get_motor_pwm(ctypes.byref(left), ctypes.byref(right))
        return left.value, right.value

    def telemetry(self) -> ControllerTelemetry:
        t = ControllerTelemetry()
        self._lib.sim_get_telemetry(ctypes.byref(t))
        return t

    def angle_gains(self) -> Gains:
        g = PidGains()
        self._lib.sim_get_angle_gains(ctypes.byref(g))
        return Gains(g.kp, g.ki, g.kd)

    def speed_gains(self) -> Gains:
        g = PidGains()
        self._lib.sim_get_speed_gains(ctypes.byref(g))
        return Gains(g.kp, g.ki, g.kd)

    def set_angle_gains(self, kp, ki, kd):
        self._lib.sim_set_angle_gains(kp, ki, kd)

    def set_speed_gains(self, kp, ki, kd):
        self._lib.sim_set_speed_gains(kp, ki, kd)

    def filter_alpha(self) -> float:
        return self._lib.sim_get_filter_alpha()

    def set_filter_alpha(self, alpha):
        self._lib.sim_set_filter_alpha(alpha)

    def set_target_speed(self, speed_mps):
        self._lib.sim_set_target_speed(speed_mps)

    def start_measuring(self):
        """Wiggle for 3.5 s to find out what is standing on the robot."""
        self._lib.sim_start_measuring()

    def is_measuring(self):
        return self._lib.sim_is_measuring() == 1

    def estimate_load(self):
        """The firmware's estimate of (a, b), or None if it has none."""
        a, b = ctypes.c_float(), ctypes.c_float()
        if not self._lib.sim_estimate_load(ctypes.byref(a), ctypes.byref(b)):
            return None
        return a.value, b.value

    def start_tuning(self):
        """Let the robot find its own gains (firmware/core/gain_tuner.h)."""
        self._lib.sim_start_tuning()

    def tuner(self):
        """(b that the gains are for, shake, wiggling) of the gain tuner."""
        b, shake, wiggling = ctypes.c_float(), ctypes.c_float(), ctypes.c_int32()
        self._lib.sim_get_tuner(ctypes.byref(b), ctypes.byref(shake), ctypes.byref(wiggling))
        return b.value, shake.value, wiggling.value == 1

    def network_gains(self, a, b):
        """Firmware gain network: (angle Gains, speed Gains), or None if it
        rejects (a, b). Does not apply them."""
        angle, speed = PidGains(), PidGains()
        if not self._lib.sim_network_gains(a, b, ctypes.byref(angle), ctypes.byref(speed)):
            return None
        return Gains(angle.kp, angle.ki, angle.kd), Gains(speed.kp, speed.ki, speed.kd)
