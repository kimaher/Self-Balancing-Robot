# Self-Balancing Robot

Firmware for a two-wheeled self-balancing robot (Yahboom STM32 balance car:
STM32F103RCT6, 6-axis IMU, two encoder gear motors), plus a Python physics
simulator that runs **the same C++ control code** so it can be built and tested
before the hardware arrives.

```
            target speed (0 = stay put)
                 |
                 v
          +-------------+  target   +-------------+  duty   +--------+
   +----->|  SPEED PID  |---angle-->|  ANGLE PID  |-------->| motors |
   |      |  (50 Hz)    |           |  (200 Hz)   |         +--------+
   |      +-------------+           +-------------+             |
   |                                   ^      ^                 |
   |  wheel speed                tilt  |      | tilt rate       |
   +--- encoders <---------------------+------+---- IMU <-------+
                                  complementary filter
```

## Repository layout

| Path | What it is |
|---|---|
| `firmware/core/` | Hardware-independent control code. **Runs unchanged in sim and on the robot.** |
| `firmware/core/config.h` | Every tunable number: loop rate, gains, limits, wheel size |
| `firmware/core/robot_hardware.h` | The hardware interface: `readImu`, `readEncoders`, `setMotorPwm` |
| `firmware/core/complementary_filter.*` | Tilt estimation from gyro + accelerometer |
| `firmware/core/pid.*` | Generic PID with anti-windup |
| `firmware/core/balance_controller.*` | State machine, cascaded PID and safety cut-off |
| `firmware/sim/sim_bridge.cpp` | `SimHardware` + a C API so Python can drive the controller |
| `firmware/stm32/` | `Stm32Hardware` (HAL: I2C, timers, GPIO), FreeRTOS task, board wiring |
| `simulator/` | Python physics, sensor noise, GUI, automated tests |

## Running the simulator

Needs Python 3.10+, matplotlib, and a C++ compiler (Windows: Visual Studio
Build Tools with the C++ workload, or MinGW; Linux: `g++`; macOS: Xcode
command-line tools).

```bash
pip install -r requirements.txt
cd simulator
python sim.py            # interactive simulator (compiles the C++ automatically)
python test_sim.py       # automated checks: 10 scenarios
python sim.py --gif demo.gif   # record a scripted demo
python root_locus.py     # root locus plots: where each gain becomes unstable
```

`build.py` recompiles the C++ into `simulator/build/robot_core.dll`
(`.so`/`.dylib`) whenever a C++ file changes. It uses the same flags as an
embedded build (`-fno-exceptions -fno-rtti`).

**In the window:** *Push* buttons (or ← / → keys) shove the robot; *Reset* (R)
picks it up and restarts; sliders change the gains live. At start the robot is
"held" for 1 s of gyro calibration plus 0.5 s upright before it is released.

**Things to try:**

| Experiment | What you'll see |
|---|---|
| Speed loop Kp, Ki → 0 | The angle loop alone can't stay put. The IMU is mounted 1.5° off, so "level" isn't really level: it rolls away for a metre and falls |
| Angle Kd → 0.006+ | Motor duty chatters full-on/full-off every tick: the D-gain is too high for a 5 ms loop |
| Angle Kd → 0 | Surprisingly, it still balances. The 30:1 geared motors' back-EMF acts as a built-in damper. Expect the real robot (gear backlash, different motor driver) to rely on Kd more |
| Filter alpha → 0.90 | The estimate (blue) follows the noisy accelerometer (grey), the motors chatter, and pushes fool it by several degrees |
| Push force 8 N | Motors saturate, it falls past 40°, and the safety cut-off turns the motors off |
| Target speed 0.3 m/s | It leans forward to accelerate, then holds the speed |

## How it works

### 1. Fixed-rate loop
`BalanceController::step()` runs every 5 ms (200 Hz). Each tick: read
sensors → estimate tilt → run control → set motors. The fixed rate matters
because the filter and the PID integral and derivative terms assume a constant `dt`.

### 2. Tilt estimation: complementary filter
- **Gyro**: measures rotation *rate*. Integrating it is smooth and fast but drifts.
- **Accelerometer**: measures gravity, so `atan2(-ax, az)` gives the tilt with no
  drift. But it's noisy, and while the robot accelerates it's simply wrong.

```
angle = 0.995 * (angle + gyro_rate * dt) + 0.005 * accel_angle
```
The gyro handles anything faster than ~1 s; the accelerometer slowly corrects
drift. The gyro's constant bias is measured at start-up (1 s average while still).
Alpha 0.995 was chosen in simulation: a balancing robot is always accelerating,
and 0.98 gave about 3× the angle error after a push.

### 3. Cascaded PID
- **Inner loop (200 Hz), angle → motor duty.** If the robot leans forward,
  drive the wheels forward to get back under it. The D term uses the gyro rate
  directly instead of differencing the angle, so it's much less noisy.
- **Outer loop (50 Hz), wheel speed → target angle.** To slow down when moving
  forward, the robot must *lean back*, and to lean back the wheels first have to
  speed up briefly. So the outer loop doesn't command the motors. It commands a
  lean angle and lets the inner loop achieve it. Its I term integrates speed
  error, which is position error, so the robot returns to where it started and
  automatically finds the true balance point even if the IMU is mounted crooked.
- The outer loop is slower so the inner loop can settle at each new target
  before the target changes again.
- **Wheel speed:** the motors are bolted to the body, so encoders measure wheel
  rotation *relative to the body*. The code adds back the body's own rotation to
  get speed over the ground.

**Where the gains came from:** `simulator/lqr_design.py` computes an optimal
(LQR) state-feedback controller for the linearised model. That feedback maps
exactly onto the cascaded PID gains. The result was rounded and checked in the
noisy simulation (`test_sim.py`). Kd was then set about 30% below the measured
chatter limit, to leave margin for delays the real robot adds.

**Stability limits:** `simulator/root_locus.py` sweeps each gain and plots how
the closed-loop poles move. It predicts angle Kp must be above ~0.05 (below
that it falls), angle Kd must stay below ~0.0058 (a pole crosses at 100 Hz,
which is exactly the every-tick chatter), and speed Kp must be above ~6. These
match what the full simulation does.

### 4. Safety

```
 power on --> CALIBRATING --(1 s)--> WAITING_FOR_UPRIGHT --(held within 5° for 0.5 s)--> BALANCING
                                         ^                                                  |
                                         +------- tilt > 40°  or  IMU read fails ------------+
```
Outside `BALANCING` the motors are always off, so a fallen robot doesn't drive
across the floor, and it won't start while you're still picking it up.

### 5. Hardware abstraction
The controller only calls three virtual functions on a `RobotHardware&`.
`SimHardware` gets its data from Python; `Stm32Hardware` gets it from I2C and
timers. The hardware layer also converts everything to one convention
(X forward, Z up, + tilt = leaning forward, + duty = roll forward), so axis
flips and mirrored motors never leak into the control code.

### 6. Embedded rules followed
No `new`/`malloc` (all objects are fixed-size globals; the FreeRTOS task uses
`xTaskCreateStatic`), no exceptions or RTTI, fixed-width integer types, every
output clamped, integrators limited (anti-windup), and every tunable value in
`config.h`.

### 7. The simulator
- **Physics** (`physics.py`): wheeled inverted pendulum from Lagrange's
  equations, integrated with RK4 at 1 kHz. DC motor model with back-EMF
  (torque drops as speed rises) and gearbox friction. The motor duty is held
  constant between control ticks, like real PWM.
- **Sensors**: accelerometer noise, plus the real acceleration of the IMU chip
  (it sits above the axle, so it swings); gyro noise, a random constant bias and
  slow bias drift; a 1.5° IMU mounting error; encoders that only count whole ticks.
- **Bridge**: `sim_bridge.cpp` exposes `extern "C"` functions; `robot_lib.py`
  calls them with `ctypes`. Each tick Python computes sensor readings → C++
  `step()` → motor duty → Python physics.
- **Parameters** come from the kit's specs: 942 g, 140 mm tall, 520 motors
  (1:30, 333 rpm, 12 V), 11-line encoders. They're kept separate from
  `config.h` on purpose, so a wrong number in the firmware (e.g. the encoder
  count) shows up as wrong behaviour in the sim. A test checks the two agree.
- **Limitations**: 2-D only (no turning), ideal motor driver, and some guessed
  parameters (marked `GUESS` in `RobotParams`): centre-of-mass height,
  wheel diameter, motor stall torque. Measure your robot and update
  `RobotParams` for a closer match.

## Running on the physical robot

> The STM32 code is written against the STM32 HAL and FreeRTOS but has **not
> been run on hardware yet**. Pin, timer and sign choices in
> `firmware/stm32/board_config.h` are typical guesses marked `TODO`. Check
> them against the Yahboom schematic first.

### 1. Create the project (STM32CubeIDE)
New STM32 project for **STM32F103RCTx**, then in the `.ioc` configurator:

| Peripheral | Setting |
|---|---|
| RCC / Clock | HSE crystal, SYSCLK 72 MHz |
| SYS | Debug: Serial Wire. Timebase source: **TIM6** (FreeRTOS uses SysTick) |
| I2C1 (IMU) | Fast mode, 400 kHz |
| TIM1 (motor PWM) | CH1 + CH4 PWM, prescaler 0, period 7199 → 10 kHz |
| TIM2, TIM4 (encoders) | Combined channels: Encoder Mode TI1 and TI2, period 65535, input filter ~6 |
| GPIO outputs | Direction pins labelled `AIN1`, `AIN2`, `BIN1`, `BIN2` (and `STBY` if present) |
| FreeRTOS | CMSIS_V2, `TICK_RATE_HZ` = 1000, static allocation enabled |

### 2. Add this code
1. Right-click the project → *Convert to C++*.
2. Copy `firmware/core` and `firmware/stm32` into the project and add both
   folders as source and include paths.
3. In `main.c`, inside `/* USER CODE BEGIN 2 */`, add
   `extern void app_init(void); app_init();` (before the scheduler starts).
4. Fix the `TODO`s in `board_config.h`.

Flash with an ST-Link (SWD). If you don't have one, the Yahboom board usually
supports the USB-serial bootloader (BOOT0 + STM32CubeProgrammer/FlyMcu); see the
kit's docs.

### 3. Bring-up checks, with the wheels off the ground
Use the debugger's *Live Expressions* on `g_telemetry` and `g_hardware`:
1. **IMU:** tilt the robot forward → `angleDeg` positive, `gyroRateDps`
   positive while tipping forward. Otherwise fix the axis/sign in `board_config.h`.
2. **Encoders:** roll each wheel forward by hand → `g_hardware.leftTotal_` /
   `rightTotal_` increase. Otherwise flip `*_ENCODER_SIGN`.
3. **Motors:** temporarily call `g_hardware.setMotorPwm(0.2f, 0.2f)` at the end
   of `app_init()` → both wheels must spin *forward*. Otherwise flip
   `*_MOTOR_SIGN`. Remove the line afterwards.
4. **Loop rate:** toggle a spare GPIO in `controlTask` and check 200 Hz on a
   scope or logic analyser.

### 4. First balance and tuning
Hold it upright, power on, keep it still for 1 s (calibration), keep it upright
0.5 s, and it starts. Keep your hands ready. Real motors and gearboxes differ
from the model, so expect to re-tune:
1. Set speed gains to 0. Raise angle Kp until it fights hard to stay up and
   starts oscillating, then add Kd until the oscillation is damped.
   Fast buzzing means Kd (or Kp) is too high.
2. Add speed Kp until it stops drifting fast, then speed Ki until it holds its spot.
3. If it won't move for small commands, measure and set `MOTOR_DEADBAND_DUTY`.

## Interview cheat sheet

- **Why a complementary filter, not a Kalman filter?** It needs one tuning
  parameter and a few multiplies per tick, and for a single tilt angle it gets
  most of the benefit. A Kalman filter would also estimate the gyro bias online.
- **Why cascaded control?** Speed can't be controlled directly: the robot has
  to lean to accelerate. The outer loop turns a speed goal into a lean goal.
- **Why does the speed loop look "backwards"?** It's non-minimum phase: to stop
  it must first speed up so it can lean back. Commanding an angle handles this
  naturally.
- **What limits the gains?** The loop rate. Above Kd ≈ 0.005 the motors
  overreact within one 5 ms tick and the output chatters (visible in the sim).
- **Why no dynamic memory?** Heap fragmentation and allocation failures are
  hard to predict. With everything static, RAM use is known when it links.
- **Why `vTaskDelayUntil`?** It wakes at fixed times, so the period doesn't
  grow with the loop's own execution time.
- **The F103 has no FPU.** Floats are software-emulated, but a few hundred
  float operations at 200 Hz are a small part of the 5 ms budget. Fixed-point
  would be the optimisation if it became a problem.
- **How did you test without hardware?** The same C++ compiled into a shared
  library, driven by a physics simulation with realistic noise, plus automated
  scenario tests (balance, push recovery, safety cut-off, sensor failure).
