"""
Closed-loop simulation: physics -> sensor model -> C++ controller -> physics,
one control period (5 ms) per tick(). Used by sim.py and test_sim.py.
"""

from physics import NoiseParams, RobotParams, RobotPhysics, SensorModel
from robot_lib import STATE_BALANCING, RobotController


class Simulation:
    def __init__(self, seed=None, initial_tilt_deg=2.0):
        self.controller = RobotController()
        self.dt = self.controller.dt
        # Physics uses the robot's real specs, independent of config.h.
        self.params = RobotParams()
        self.noise = NoiseParams()
        self.physics = RobotPhysics(self.params)
        self.sensors = SensorModel(self.noise, seed=seed)
        self.initial_tilt_deg = initial_tilt_deg

        self.push_force = 0.0
        self.push_time_left = 0.0
        self.imu_fault = False
        self.reset()

    def reset(self):
        """Power-cycle with the robot held slightly tilted. It is released
        once the controller reaches BALANCING."""
        self.controller.reset()
        self.physics.reset(theta_deg=self.initial_tilt_deg)
        self.held = True
        self.time = 0.0
        self.duty = 0.0
        self.push_force = 0.0
        self.push_time_left = 0.0

    def push(self, force_newtons, duration=0.1):
        """Horizontal push at push_height, + = forwards."""
        self.push_force = force_newtons
        self.push_time_left = duration

    def tick(self):
        accel, gyro = self.sensors.read_imu(self.physics)
        left, right = self.sensors.read_encoders(self.physics)

        self.controller.set_imu(accel, gyro, ok=not self.imu_fault)
        self.controller.set_encoders(left, right)
        self.controller.step()
        left_duty, right_duty = self.controller.motor_pwm()
        self.duty = 0.5 * (left_duty + right_duty)

        telemetry = self.controller.telemetry()
        if self.held and telemetry.state == STATE_BALANCING:
            self.held = False

        force = self.push_force if self.push_time_left > 0 else 0.0
        if not self.held:
            self.physics.step(self.dt, self.duty, force)
        self.push_time_left -= self.dt
        self.time += self.dt
        return telemetry
