"""
Interactive simulator running the firmware's C++ controller.

    python sim.py                 # interactive window
    python sim.py --mass 1.55 --height 0.30   # with a payload on top [kg, m]
    python sim.py --gif demo.gif  # record a scripted demo

Controls: Push buttons or Left/Right keys push, Reset or R restarts,
sliders change gains live, checkbox toggles sensor noise.
"""

import argparse
import math
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Polygon
from matplotlib.widgets import Button, CheckButtons, Slider

from batch_sim import add_payload
from physics import RobotPhysics
from robot_lib import STATE_NAMES
from simulation import Simulation

HISTORY_SECONDS = 6.0
VIEW_HALF_WIDTH = 0.20  # side view, metres either side of the robot

# Free the arrow keys and "r" from matplotlib's default shortcuts.
for key, name in (("left", "keymap.back"), ("right", "keymap.forward"), ("r", "keymap.home")):
    if key in plt.rcParams[name]:
        plt.rcParams[name].remove(key)


class SimulatorApp:
    def __init__(self, payload_mass=0.0, payload_height=0.0):
        self.sim = Simulation()
        self.payload_height = payload_height
        self.sim.params = add_payload(self.sim.params, payload_mass, payload_height)
        self.sim.physics = RobotPhysics(self.sim.params)
        self.sim.reset()
        self.ctrl = self.sim.controller
        n = int(HISTORY_SECONDS / self.sim.dt)
        self.history = {k: deque(maxlen=n) for k in
                        ("t", "true", "est", "accel", "target", "duty", "speed")}
        self._build_figure()
        self._build_controls()
        self.last_wall_time = None

    # ------------------------------------------------------------------ layout

    def _build_figure(self):
        self.fig = plt.figure(figsize=(13, 8.2))
        self.fig.canvas.manager.set_window_title("Self-balancing robot simulator")

        # --- Side view of the robot ---
        ax = self.fig.add_axes([0.04, 0.40, 0.44, 0.56])
        ax.set_aspect("equal")
        ax.set_ylim(-0.03, max(0.30, 0.18 + self.payload_height))
        ax.set_yticks([])
        ax.set_xlabel("position [m]")
        ax.set_title("Side view")
        p = self.sim.params
        self.ground, = ax.plot([], [], color="0.4", lw=1)
        ax.axhline(0, color="0.2", lw=2)
        self.wheel = Circle((0, p.wheel_radius), p.wheel_radius, fc="0.25", ec="k")
        self.spoke, = ax.plot([], [], color="w", lw=2)
        self.body = Polygon([[0, 0]] * 4, closed=True, fc="#4C8BF5", ec="k", alpha=0.9)
        self.com, = ax.plot([], [], "o", color="orange", ms=6)
        self.payload = Polygon([[0, 0]] * 4, closed=True, fc="0.6", ec="k", alpha=0.9)
        ax.add_patch(self.payload)
        ax.add_patch(self.body)
        ax.add_patch(self.wheel)
        self.push_arrow = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                                      arrowprops=dict(arrowstyle="->", color="red", lw=3))
        self.status = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top",
                              family="monospace", fontsize=9)
        self.banner = ax.text(0.5, 0.55, "", transform=ax.transAxes, ha="center",
                              fontsize=16, color="red", weight="bold")
        self.ax_robot = ax

        # --- Tilt plot ---
        ax = self.fig.add_axes([0.56, 0.70, 0.41, 0.26])
        ax.set_title("Tilt angle [deg]  (+ = leaning forward)")
        self.l_accel, = ax.plot([], [], color="0.75", lw=0.8, label="accelerometer only")
        self.l_true, = ax.plot([], [], color="k", lw=1.5, label="true")
        self.l_est, = ax.plot([], [], color="#4C8BF5", lw=1.2, label="filter estimate")
        self.l_target, = ax.plot([], [], color="orange", lw=1.2, ls="--", label="target (speed loop)")
        ax.legend(loc="upper left", fontsize=8, ncol=2)
        ax.grid(alpha=0.3)
        self.ax_tilt = ax

        # --- Motor / speed plot ---
        ax = self.fig.add_axes([0.56, 0.40, 0.41, 0.24])
        ax.set_title("Motor duty [-1..1]  and  wheel speed [m/s]")
        self.l_duty, = ax.plot([], [], color="crimson", lw=1, label="motor duty")
        self.l_speed, = ax.plot([], [], color="green", lw=1.2, label="wheel speed (encoders)")
        ax.set_ylim(-1.05, 1.05)
        ax.set_xlabel("time [s]")
        ax.legend(loc="upper left", fontsize=8, ncol=2)
        ax.grid(alpha=0.3)
        self.ax_motor = ax

    def _build_controls(self):
        fig = self.fig
        ag, sg = self.ctrl.angle_gains(), self.ctrl.speed_gains()

        def slider(x, y, label, lo, hi, init, fmt, width=0.20):
            ax = fig.add_axes([x, y, width, 0.025])
            return Slider(ax, label, lo, hi, valinit=init, valfmt=fmt)

        fig.text(0.04, 0.33, "Inner loop: tilt angle -> motor duty", weight="bold")
        self.s_akp = slider(0.07, 0.29, "Kp", 0.0, 0.6, ag.kp, "%.3f")
        self.s_aki = slider(0.07, 0.25, "Ki", 0.0, 1.0, ag.ki, "%.3f")
        self.s_akd = slider(0.07, 0.21, "Kd", 0.0, 0.015, ag.kd, "%.4f")

        fig.text(0.37, 0.33, "Outer loop: wheel speed -> target tilt", weight="bold")
        self.s_skp = slider(0.40, 0.29, "Kp", 0.0, 40.0, sg.kp, "%.1f")
        self.s_ski = slider(0.40, 0.25, "Ki", 0.0, 25.0, sg.ki, "%.1f")
        self.s_skd = slider(0.40, 0.21, "Kd", 0.0, 3.0, sg.kd, "%.2f")

        fig.text(0.70, 0.33, "Filter / commands", weight="bold")
        self.s_alpha = slider(0.76, 0.29, "filter alpha", 0.90, 0.999, self.ctrl.filter_alpha(), "%.3f", 0.15)
        self.s_speed = slider(0.76, 0.25, "target speed", -0.5, 0.5, 0.0, "%.2f m/s", 0.15)
        self.s_push = slider(0.76, 0.21, "push force", 0.5, 10.0, 3.0, "%.1f N", 0.15)

        for s in (self.s_akp, self.s_aki, self.s_akd, self.s_skp, self.s_ski,
                  self.s_skd, self.s_alpha, self.s_speed):
            s.on_changed(lambda _value: self.apply_settings())

        self.b_back = Button(fig.add_axes([0.07, 0.07, 0.10, 0.06]), "<- Push")
        self.b_fwd = Button(fig.add_axes([0.18, 0.07, 0.10, 0.06]), "Push ->")
        self.b_reset = Button(fig.add_axes([0.29, 0.07, 0.10, 0.06]), "Reset")
        self.b_defaults = Button(fig.add_axes([0.40, 0.07, 0.12, 0.06]), "Default gains")
        self.c_noise = CheckButtons(fig.add_axes([0.55, 0.06, 0.16, 0.08]),
                                    ["Sensor noise"], [True])
        self.b_back.on_clicked(lambda _e: self.push(-1))
        self.b_fwd.on_clicked(lambda _e: self.push(+1))
        self.b_reset.on_clicked(lambda _e: self.reset())
        self.b_defaults.on_clicked(lambda _e: self.restore_defaults())
        self.c_noise.on_clicked(self.toggle_noise)
        fig.text(0.74, 0.08, "Keys:  <- / -> push,   R reset\n"
                             "Robot arms after 1 s gyro calibration\n"
                             "+ 0.5 s held upright.", fontsize=9, va="center")
        fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.default_values = {s: s.val for s in (self.s_akp, self.s_aki, self.s_akd,
                                                  self.s_skp, self.s_ski, self.s_skd,
                                                  self.s_alpha)}

    # ------------------------------------------------------------------ actions

    def apply_settings(self):
        self.ctrl.set_angle_gains(self.s_akp.val, self.s_aki.val, self.s_akd.val)
        self.ctrl.set_speed_gains(self.s_skp.val, self.s_ski.val, self.s_skd.val)
        self.ctrl.set_filter_alpha(self.s_alpha.val)
        self.ctrl.set_target_speed(self.s_speed.val)

    def push(self, direction):
        self.sim.push(direction * self.s_push.val)

    def reset(self):
        self.sim.reset()
        self.apply_settings()  # C++ reset clears the target speed
        for h in self.history.values():
            h.clear()

    def restore_defaults(self):
        for s, v in self.default_values.items():
            s.set_val(v)

    def toggle_noise(self, _label):
        self.sim.sensors.enabled = self.c_noise.get_status()[0]

    def on_key(self, event):
        if event.key == "left":
            self.push(-1)
        elif event.key == "right":
            self.push(+1)
        elif event.key == "r":
            self.reset()

    # ------------------------------------------------------------------ simulation

    def advance(self, n_ticks):
        for _ in range(n_ticks):
            tel = self.sim.tick()
            h = self.history
            h["t"].append(self.sim.time)
            h["true"].append(math.degrees(self.sim.physics.theta))
            h["est"].append(tel.angleDeg)
            h["accel"].append(tel.accelAngleDeg)
            h["target"].append(tel.targetAngleDeg)
            h["duty"].append(self.sim.duty)
            h["speed"].append(tel.wheelSpeedMps)
        return tel

    def realtime_frame(self, _frame):
        """Animation callback: run as many ticks as real time has passed."""
        now = time.perf_counter()
        if self.last_wall_time is None:
            self.last_wall_time = now
        n = int((now - self.last_wall_time) / self.sim.dt)
        n = max(1, min(n, 20))  # if drawing is slow, slow down rather than jump
        self.last_wall_time += n * self.sim.dt
        if now - self.last_wall_time > 0.1:
            self.last_wall_time = now
        tel = self.advance(n)
        self.draw(tel)

    # ------------------------------------------------------------------ drawing

    def draw(self, tel):
        phys, p = self.sim.physics, self.sim.params
        x, th, r = phys.x, phys.theta, p.wheel_radius

        # Side view, camera follows the robot.
        ax = self.ax_robot
        ax.set_xlim(x - VIEW_HALF_WIDTH, x + VIEW_HALF_WIDTH)
        gx, gy = [], []
        start = math.floor((x - VIEW_HALF_WIDTH) * 10) / 10
        for i in range(int(2 * VIEW_HALF_WIDTH * 10) + 2):  # tick every 10 cm
            m = start + i * 0.1
            gx += [m, m, float("nan")]
            gy += [0.0, -0.015, float("nan")]
        self.ground.set_data(gx, gy)

        self.wheel.center = (x, r)
        wheel_angle = x / r  # rolling without slipping
        self.spoke.set_data([x, x + r * math.sin(wheel_angle)],
                            [r, r + r * math.cos(wheel_angle)])

        def body_point(bx, bz):  # body frame -> world (tilted about the axle)
            return (x + bx * math.cos(th) + bz * math.sin(th),
                    r - bx * math.sin(th) + bz * math.cos(th))

        w = 0.025
        self.body.set_xy([body_point(-w, 0), body_point(w, 0),
                          body_point(w, p.body_height), body_point(-w, p.body_height)])
        top = p.body_height + self.payload_height
        self.payload.set_xy([body_point(-w, p.body_height), body_point(w, p.body_height),
                             body_point(w, top), body_point(-w, top)])
        self.com.set_data(*[[c] for c in body_point(0, p.com_height)])

        if self.sim.push_time_left > 0 and not self.sim.held:
            tip = body_point(0, p.push_height)
            direction = math.copysign(1, self.sim.push_force)
            self.push_arrow.xy = tip
            self.push_arrow.set_position((tip[0] - direction * 0.12, tip[1]))
            self.push_arrow.set_visible(True)
        else:
            self.push_arrow.set_visible(False)

        state = STATE_NAMES.get(tel.state, "?")
        self.status.set_text(
            f"time        {self.sim.time:6.2f} s\n"
            f"state       {state}{'  (held by hand)' if self.sim.held else ''}\n"
            f"true tilt   {math.degrees(th):+6.2f} deg\n"
            f"estimate    {tel.angleDeg:+6.2f} deg\n"
            f"speed       {phys.x_dot:+6.2f} m/s\n"
            f"motor duty  {self.sim.duty:+6.2f}\n"
            f"safety trips {tel.safetyTrips}")
        if phys.fallen:
            self.banner.set_text("FELL OVER - press Reset")
        elif tel.safetyTrips and tel.state != 2:
            self.banner.set_text("SAFETY CUT-OFF: motors off")
        else:
            self.banner.set_text("")

        # Time plots
        h = self.history
        t = list(h["t"])
        for line, key in ((self.l_true, "true"), (self.l_est, "est"), (self.l_accel, "accel"),
                          (self.l_target, "target"), (self.l_duty, "duty"),
                          (self.l_speed, "speed")):
            line.set_data(t, h[key])
        if t:
            t1 = max(t[-1], HISTORY_SECONDS)
            for a in (self.ax_tilt, self.ax_motor):
                a.set_xlim(t1 - HISTORY_SECONDS, t1)
            recent = list(h["true"]) + list(h["est"]) + list(h["target"])
            lim = max(5.0, min(45.0, max(abs(v) for v in recent) * 1.2))
            self.ax_tilt.set_ylim(-lim, lim)

    # ------------------------------------------------------------------ run modes

    def run_interactive(self):
        self.anim = FuncAnimation(self.fig, self.realtime_frame, interval=30,
                                  cache_frame_data=False)
        plt.show()

    def record_gif(self, path, seconds=14.0, fps=20):
        """Scripted demo: balance, get pushed both ways, drive, stop."""
        script = [(4.0, lambda: self.sim.push(3.0)),
                  (6.5, lambda: self.sim.push(-4.0)),
                  (9.0, lambda: self.s_speed.set_val(0.3)),
                  (11.0, lambda: self.s_speed.set_val(0.0))]
        ticks_per_frame = round(1.0 / fps / self.sim.dt)

        def frame(_i):
            while script and self.sim.time >= script[0][0]:
                script.pop(0)[1]()
            self.draw(self.advance(ticks_per_frame))

        n_frames = int(seconds * fps)
        anim = FuncAnimation(self.fig, frame, frames=n_frames, cache_frame_data=False)
        anim.save(path, writer=PillowWriter(fps=fps), dpi=55)
        print(f"Saved {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gif", help="record a scripted demo to this GIF file and exit")
    parser.add_argument("--mass", type=float, default=0.0, help="payload mass [kg]")
    parser.add_argument("--height", type=float, default=0.0, help="payload height [m]")
    args = parser.parse_args()

    if args.gif:
        plt.switch_backend("Agg")  # draw off-screen (must happen before the figure exists)
    app = SimulatorApp(args.mass, args.height)
    if args.gif:
        app.record_gif(args.gif)
    else:
        app.run_interactive()


if __name__ == "__main__":
    main()
