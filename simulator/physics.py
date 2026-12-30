"""
Plant model for the simulator: a 2-D wheeled inverted pendulum with DC gear
motors, plus a sensor model (IMU + encoders) with noise.

State (side view, facing +x):
    x      axle position [m]
    theta  body tilt [rad], + = leaning forward
    alpha  wheel angle relative to the body [rad] (what the encoders see)
"""

import math
import random
from dataclasses import dataclass

G = 9.81


@dataclass
class RobotParams:
    """Yahboom balance car: 942 g, 194 x 84 x 140 mm, 520 motors (1:30,
    ~333 rpm @ 12 V), 11-line Hall encoders. The rest of the values were 
    guessed or measured from the real robot."""
    body_mass: float = 0.84        # everything except wheels, incl. motors [kg]
    wheel_mass: float = 0.10       # both wheels [kg] (GUESS)

    wheel_radius: float = 0.0335   # [m]
    body_height: float = 0.107     # axle to top [m]
    com_height: float = 0.035      # axle to body CoM [m]
    body_inertia: float = 0.00103   # about CoM [kg m^2]
    wheel_inertia: float = 5e-5    # both wheels [kg m^2]
    # Both motors' spinning rotors, as felt at the wheels: real inertia * 30^2 gears.
    rotor_inertia: float = 0.0019  # from spinup_test.c's 69 ms [kg m^2]

    # Per motor, at the wheel: torque = stall * duty - (stall / no_load) * speed
    # spinup_test.c: speed rises in a straight line from 0 at 1440 counts, as if the
    # motor got (2 * counts/2880 - 1) of full voltage. Duty 1 = 2600 counts = 0.81 of it.
    stall_torque: float = 0.515    # tuned, not measured (the listed 0.47 would give 0.38) [N m]
    no_load_speed: float = 27.0    # about 26 with friction, measured about 28 [rad/s]
    friction: float = 0.002        # viscous [N m s/rad]

    # The next five were tuned until the sim did what the real robot did in every test
    # run (2026-12-29, see test_moves_like_the_real_robot). They were not measured.
    # Small duties push harder than a straight line says, because the firmware starts
    # at 1400 counts. The wheels start anywhere from 1370 to 1420 counts depending on
    # their position, so the extra fades in instead of jumping:
    #   extra duty = small_duty_boost * tanh(duty / boost_range)
    small_duty_boost: float = 0.031
    boost_range: float = 0.034
    # Dry gearbox friction per kg of payload. add_payload() uses it to set
    # dry_friction, which is the total for both motors [N m].
    load_friction: float = 0.036   # [N m per kg]
    dry_friction: float = 0.021    # with nothing on top [N m]
    # The floor slows the rolling wheels with this fraction of the robot's weight.
    # Without it the robot sways forever in runs where the real one comes to rest.
    rolling_resistance: float = 0.012

    # Time from reading the IMU until the motors push. Until then they keep giving
    # the old duty. Tuned, not measured. Half a ms makes a visible difference.
    motor_delay: float = 0.0136    # [s]

    # Kept separate from config.h on purpose so a mismatch shows up in tests.
    encoder_lines: int = 11
    gear_ratio: int = 30

    imu_height: float = 0.08       # above axle [m], measured
    push_height: float = 0.09      # where disturbances are applied [m]
    fallen_angle_deg: float = 80.0

    @property
    def encoder_counts_per_rev(self):
        return self.encoder_lines * 4 * self.gear_ratio


class RobotPhysics:
    def __init__(self, params: RobotParams):
        self.p = params
        self.reset()

    def reset(self, theta_deg=0.0):
        self.x = 0.0
        self.x_dot = 0.0
        self.theta = math.radians(theta_deg)
        self.theta_dot = 0.0
        self.x_ddot = 0.0      # kept for the accelerometer model
        self.theta_ddot = 0.0
        self.motor_duty = 0.0     # what the motors give now, motor_delay behind the command
        self.waiting_duties = []  # commands that haven't reached the motors yet, 1 ms apart
        self.last_arrived = 0.0   # the command that reached them 1 ms ago
        self.fallen = False

    @property
    def alpha(self):
        """Wheel angle relative to the body (rolling without slip)."""
        return self.x / self.p.wheel_radius - self.theta

    def motor_torque(self, duty, alpha_dot):
        """Total torque of both motors, including back-EMF and friction [N m]."""
        p = self.p
        duty = max(-1.0, min(1.0, duty))
        duty += p.small_duty_boost * math.tanh(duty / p.boost_range)
        per_motor = p.stall_torque * duty - (p.stall_torque / p.no_load_speed) * alpha_dot
        torque = 2.0 * per_motor - p.friction * alpha_dot
        # Dry friction is the same size at any speed, always against the motion. tanh
        # makes it change direction smoothly instead of all at once.
        torque -= p.dry_friction * math.tanh(alpha_dot / 0.3)
        return torque

    def accelerations(self, x_dot, theta, theta_dot, duty, push_force):
        """Lagrangian equations of motion, solved for (x_ddot, theta_ddot):

          [ m_total        M L cos(th) ] [x_ddot ]   [ tau/r + M L sin(th) th_dot^2 + F - R    ]
          [ M L cos(th)    I_b + M L^2 ] [th_ddot] = [ M g L sin(th) - tau + F h_push cos(th) ]

        R is the rolling resistance. The rotors (inertia J) turn with the wheel relative to the body, at
        x_dot/r - th_dot. That adds J/r^2, -J/r, -J/r and J to the left matrix.
        """
        p = self.p
        M, L, r = p.body_mass, p.com_height, p.wheel_radius
        alpha_dot = x_dot / r - theta_dot
        tau = self.motor_torque(duty, alpha_dot)

        s, c = math.sin(theta), math.cos(theta)
        J = p.rotor_inertia
        a11 = p.wheel_mass + p.wheel_inertia / r**2 + M + J / r**2
        a12 = M * L * c - J / r
        a21 = M * L * c - J / r
        a22 = p.body_inertia + M * L**2 + J
        # Always against the motion; tanh makes it change direction smoothly.
        rolling = p.rolling_resistance * (M + p.wheel_mass) * G * math.tanh(x_dot / 0.02)
        b1 = tau / r + M * L * s * theta_dot**2 + push_force - rolling
        b2 = M * G * L * s - tau + push_force * p.push_height * c

        det = a11 * a22 - a12 * a21
        x_ddot = (b1 * a22 - a12 * b2) / det
        theta_ddot = (a11 * b2 - a21 * b1) / det
        return x_ddot, theta_ddot

    def step(self, dt, duty, push_force=0.0, substeps=5):
        """Advance by dt with the duty held constant (zero-order hold)."""
        if self.fallen:
            return
        h = dt / substeps
        # Split e.g. 11.5 ms into 11 whole steps and a part step of 0.5.
        delay_steps = math.floor(self.p.motor_delay / h + 1e-6)
        part_step = self.p.motor_delay / h - delay_steps
        for _ in range(substeps):
            self.waiting_duties.append(duty)
            if len(self.waiting_duties) > delay_steps:
                arrived = self.waiting_duties.pop(0)
                # For the first part of this step the motors still had the one before.
                self.motor_duty = part_step * self.last_arrived + (1 - part_step) * arrived
                self.last_arrived = arrived
            self._rk4(h, self.motor_duty, push_force)
            if abs(math.degrees(self.theta)) >= self.p.fallen_angle_deg:
                self.theta = math.copysign(math.radians(self.p.fallen_angle_deg), self.theta)
                self.theta_dot = self.x_dot = self.x_ddot = self.theta_ddot = 0.0
                self.fallen = True
                return
        self.x_ddot, self.theta_ddot = self.accelerations(
            self.x_dot, self.theta, self.theta_dot, self.motor_duty, push_force)

    def _rk4(self, h, duty, F):
        def deriv(xd, th, thd):
            xdd, thdd = self.accelerations(xd, th, thd, duty, F)
            return xd, xdd, thd, thdd

        x, xd, th, thd = self.x, self.x_dot, self.theta, self.theta_dot
        k1 = deriv(xd, th, thd)
        k2 = deriv(xd + h/2*k1[1], th + h/2*k1[2], thd + h/2*k1[3])
        k3 = deriv(xd + h/2*k2[1], th + h/2*k2[2], thd + h/2*k2[3])
        k4 = deriv(xd + h*k3[1], th + h*k3[2], thd + h*k3[3])
        self.x = x + h/6 * (k1[0] + 2*k2[0] + 2*k3[0] + k4[0])
        self.x_dot = xd + h/6 * (k1[1] + 2*k2[1] + 2*k3[1] + k4[1])
        self.theta = th + h/6 * (k1[2] + 2*k2[2] + 2*k3[2] + k4[2])
        self.theta_dot = thd + h/6 * (k1[3] + 2*k2[3] + 2*k3[3] + k4[3])


@dataclass
class NoiseParams:
    """Roughly MPU6050-like, with motor vibration."""
    accel_noise_g: float = 0.02
    gyro_noise_dps: float = 0.3
    gyro_bias_max_dps: float = 2.0     # initial bias drawn from +/- this
    gyro_bias_walk_dps: float = 0.002  # bias random walk per sample
    imu_mount_offset_deg: float = 2.02


class SensorModel:
    """Converts the true state into noisy sensor readings."""

    def __init__(self, noise: NoiseParams, seed=None):
        self.noise = noise
        self.enabled = True
        self.rng = random.Random(seed)
        self.gyro_bias = self.rng.uniform(-noise.gyro_bias_max_dps, noise.gyro_bias_max_dps)

    def read_imu(self, phys: RobotPhysics):
        """(accel_g[3], gyro_dps[3]) in the robot frame (X fwd, Y left, Z up)."""
        p, n = phys.p, self.noise
        th, thd, thdd = phys.theta, phys.theta_dot, phys.theta_ddot
        h = p.imu_height

        # Specific force at the IMU: cart acceleration + rotation about the
        # axle, minus gravity (so a still sensor reads +1 g up).
        ax_world = phys.x_ddot + h * (thdd * math.cos(th) - thd**2 * math.sin(th))
        az_world = -h * (thdd * math.sin(th) + thd**2 * math.cos(th))
        fx, fz = ax_world, az_world + G

        tilt = th + (math.radians(n.imu_mount_offset_deg) if self.enabled else 0.0)
        accel_x = (fx * math.cos(tilt) - fz * math.sin(tilt)) / G
        accel_z = (fx * math.sin(tilt) + fz * math.cos(tilt)) / G
        gyro_y = math.degrees(thd)

        if self.enabled:
            self.gyro_bias += self.rng.gauss(0.0, n.gyro_bias_walk_dps)
            accel_x += self.rng.gauss(0.0, n.accel_noise_g)
            accel_z += self.rng.gauss(0.0, n.accel_noise_g)
            gyro_y += self.gyro_bias + self.rng.gauss(0.0, n.gyro_noise_dps)

        accel = (accel_x, 0.0, accel_z)
        gyro = (0.0, gyro_y, 0.0)
        return accel, gyro

    def read_encoders(self, phys: RobotPhysics):
        """Quantised encoder counts (both wheels identical in 2-D)."""
        counts = math.floor(phys.alpha / (2 * math.pi) * phys.p.encoder_counts_per_rev)
        return counts, counts
