"""
Root locus of the closed loop for each PID gain (others at config.h defaults).

    python root_locus.py            (window)
    python root_locus.py --save     (writes root_locus.png)

Linearised simulator physics + the firmware's cascaded PID, discretised at
200 Hz. Discrete poles z are shown as s = ln(z) / DT; 100 Hz (Nyquist) is
the every-tick chatter mode. Simplifications: perfect sensors, no
complementary filter, outer loop treated as running every tick.
"""

import argparse
import cmath
import math

import numpy as np

from physics import RobotParams, RobotPhysics

DT = 0.005
SPEED_LOOP_DT = 4 * DT
SPEED_FILTER = 0.7
# Speed filter with the same time constant, applied every tick.
SPEED_FILTER_PER_TICK = SPEED_FILTER ** (DT / SPEED_LOOP_DT)
DEG = 180.0 / math.pi

# Defaults from config.h
DEFAULTS = dict(akp=0.18, aki=0.0, akd=0.0035, skp=20.0, ski=8.0)


def discrete_plant(physics):
    """Numerically linearised 5 ms physics step:
        s[k+1] = Ad s[k] + Bd duty[k],   s = [v, theta, theta_rate]"""
    def step(s, duty):
        physics.reset()
        physics.x, physics.x_dot, physics.theta, physics.theta_dot = s
        physics.step(DT, duty)
        return np.array([physics.x, physics.x_dot, physics.theta, physics.theta_dot])

    eps = 1e-6
    Ad = np.column_stack([(step(eps * e, 0.0) - step(-eps * e, 0.0)) / (2 * eps)
                          for e in np.eye(4)])
    Bd = (step(np.zeros(4), eps) - step(np.zeros(4), -eps)) / (2 * eps)
    # Drop x: nothing depends on it (the speed integral already tracks
    # position), so it would only add a fixed pole at z = 1.
    return Ad[1:, 1:], Bd[1:]


def closed_loop_matrix(Ad, Bd, g):
    """Closed-loop map z[k+1] = Phi z[k],
    z = [v, theta, theta_rate, angle_integral, speed_integral, v_filtered]."""
    def tick(z):
        s, ang_i, spd_i, vf = z[:3], z[3], z[4], z[5]
        v, theta_deg, rate_deg = s[0], s[1] * DEG, s[2] * DEG

        vf = SPEED_FILTER_PER_TICK * vf + (1 - SPEED_FILTER_PER_TICK) * v
        speed_err = 0.0 - vf
        spd_i = spd_i + g["ski"] * speed_err * DT
        target = g["skp"] * speed_err + spd_i

        e = theta_deg - target
        ang_i = ang_i + g["aki"] * e * DT
        duty = g["akp"] * e + ang_i + g["akd"] * rate_deg

        s_next = Ad @ s + Bd * duty
        return np.concatenate([s_next, [ang_i, spd_i, vf]])

    phi = np.column_stack([tick(e) for e in np.eye(6)])
    # A zero-gain integrator is a dead state (fake pole at z = 1): drop it.
    keep = [i for i in range(6)
            if not (i == 3 and g["aki"] == 0) and not (i == 4 and g["ski"] == 0)]
    return phi[np.ix_(keep, keep)]


def poles_s(Ad, Bd, gains):
    """Closed-loop poles mapped to the s-plane (z = 0 poles skipped)."""
    zs = np.linalg.eigvals(closed_loop_matrix(Ad, Bd, gains))
    return [cmath.log(z) / DT for z in zs if abs(z) >= 1e-9]


def is_stable(Ad, Bd, gains):
    return max(abs(z) for z in np.linalg.eigvals(closed_loop_matrix(Ad, Bd, gains))) < 1.0


def stable_range(Ad, Bd, name, values):
    ok = [v for v in values if is_stable(Ad, Bd, {**DEFAULTS, name: v})]
    return (min(ok), max(ok)) if ok else None


SWEEPS = [
    # (gain name, title, sweep from 0 up to)
    ("akp", "Inner loop Kp  (duty per deg)", 1.0),
    ("akd", "Inner loop Kd  (duty per deg/s)", 0.008),
    ("skp", "Outer loop Kp  (deg per m/s)", 60.0),
    ("ski", "Outer loop Ki  (deg per m)", 40.0),
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--save", action="store_true", help="write root_locus.png")
    args = parser.parse_args()

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    Ad, Bd = discrete_plant(RobotPhysics(RobotParams()))

    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle("Root locus: where the robot's poles move as ONE gain is swept "
                 "(others at config.h defaults)\n"
                 "Left of the dashed line = dies away (stable).  "
                 "Right = grows (falls over / chatters).", fontsize=11)

    cmap = plt.get_cmap("viridis")

    def draw(target_ax, sweep, top, default_poles):
        """Swept poles coloured by gain, defaults as X (upper half only)."""
        for v, ps in sweep:
            ps = [p for p in ps if p.imag >= 0]
            target_ax.scatter([p.real for p in ps], [p.imag / (2 * math.pi) for p in ps],
                              s=4, color=cmap(v / top))
        ps = [p for p in default_poles if p.imag >= 0]
        target_ax.scatter([p.real for p in ps], [p.imag / (2 * math.pi) for p in ps],
                          marker="x", s=70, color="k", zorder=5)
        target_ax.axvline(0, color="crimson", ls="--", lw=1)

    default_poles = poles_s(Ad, Bd, DEFAULTS)
    print("Stable range of each gain (others at defaults):")
    for ax, (name, title, top) in zip(axes.ravel(), SWEEPS):
        values = np.linspace(0.0, top, 400)
        sweep = [(v, poles_s(Ad, Bd, {**DEFAULTS, name: v})) for v in values]

        rng = stable_range(Ad, Bd, name, values)
        rng_text = "never stable" if rng is None else f"stable for {rng[0]:.4g} .. {rng[1]:.4g}"
        if rng and rng[1] >= values[-1]:
            rng_text += "+"
        print(f"  {name:4s} {rng_text}")

        draw(ax, sweep, top, default_poles)
        ax.scatter([], [], marker="x", s=70, color="k", label=f"default ({DEFAULTS[name]:g})")
        ax.axhline(100, color="0.6", ls=":", lw=1)
        ax.text(-145, 100, "100 Hz = flips every tick (chatter)", fontsize=8,
                va="bottom", color="0.4")
        ax.set_xlim(-150, 40)
        ax.set_ylim(-3, 110)
        ax.set_title(f"{title}\n{rng_text}", fontsize=10)
        ax.set_xlabel("real part [1/s]   (<0 decays, >0 grows)")
        ax.set_ylabel("oscillation frequency [Hz]")
        ax.legend(loc="center left", fontsize=8)

        # Inset: slow speed-loop poles near the origin.
        inset = ax.inset_axes([0.47, 0.30, 0.50, 0.48])
        draw(inset, sweep, top, default_poles)
        inset.set_xlim(-4, 1)
        inset.set_ylim(-0.02, 0.6)
        inset.set_title("zoom near 0 (slow speed-loop poles)", fontsize=8)
        inset.tick_params(labelsize=7)

        sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, top))
        fig.colorbar(sm, ax=ax, label=f"{name} value")

    fig.tight_layout()
    if args.save:
        fig.savefig("root_locus.png", dpi=90)
        print("wrote root_locus.png")
    else:
        plt.show()


if __name__ == "__main__":
    main()
