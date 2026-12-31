# Self-Balancing Robot That Adapts to Its Load

A two-wheeled robot that notices when its load has changed, measures the new
dynamics on board, and retunes its own controller with a small neural network.
It all runs on a 72 MHz STM32F103 with no floating-point unit.

[![Demo video: the robot adapting to a 1.55 kg bottle](https://img.youtube.com/vi/s0FUDlkl2iI/maxresdefault.jpg)](https://www.youtube.com/watch?v=s0FUDlkl2iI)

**[▶ Watch the demo (51 s)](https://www.youtube.com/watch?v=s0FUDlkl2iI)**, or jump to a part:

| Time | What happens |
|---|---|
| [0:00](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=0s) | Balances with nothing on top and recovers from a push |
| [0:09](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=9s) | The bottle goes on. The gains are now too weak, so it slowly sways |
| [0:17](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=17s) | Wiggles on purpose to measure the new load |
| [0:29](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=29s) | Balances the bottle in one spot with its new gains |
| [0:39](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=39s) | The bottle comes off. The gains are now too strong, so it jitters, then measures again (briefly out of frame) |
| [0:47](https://www.youtube.com/watch?v=s0FUDlkl2iI&t=47s) | Balances with nothing on top again |

Put a 1.55 kg water bottle on the 0.94 kg robot and the gains that held it still are
suddenly too weak, so it sways. After a few seconds it wiggles on purpose, works out how
strongly its motors now tip it, switches to new gains and stands still again. Take the
bottle off and it adapts back.

## Highlights

- **On-board system identification:** least squares on IMU, encoder and motor data
- **Neural network gain scheduling:** 60 weights turn the measurement into four controller gains
- **The same C++ in simulation and on the robot:** the control code is hardware-independent
- **A simulator matched to the real robot:** it is checked against 27 gain and load combinations tried on the hardware
- **Small:** about 39 KB of flash and 10 KB of RAM for the whole program, including FreeRTOS and the kit's drivers

## Results

**Choosing gains** (simulation, 200 loads never used in training, 64 runs each). The score
combines position, speed, tilt and motor effort; lower is better.

| Controller | Score | Network's improvement |
|---|---|---|
| Best single set of gains for all loads | 0.405 | 24% |
| LQR gains for each load, weights tuned on the same score | 0.468 | 34% |
| **Neural network** | **0.307** | |

The improvement is about the same (26% and 34%) when the simulated robots also get varied
motors, friction, delay and sensor alignment, plus a 5% measurement error.

**Measuring the load** (simulation, 32 robots with varied hardware, from bare to 1.55 kg):
the motor effect `b` is typically within 2% of the true value, and within 6% in the worst case.

**On the real robot**, the bottle swayed about 10 cm on the bare robot's gains and less than
3 cm on gains chosen for it (judged by eye, gains set by hand). The adaptive version now
makes that switch by itself.

## How it works

```mermaid
flowchart LR
    IMU -->|gyro + accelerometer| F[Complementary filter]
    F -->|tilt| A[Angle PID<br/>200 Hz]
    ENC[Encoders] -->|wheel speed| S[Speed PID<br/>50 Hz]
    S -->|target tilt| A
    A -->|duty| M[Motors]
    F --> T[Gain tuner]
    ENC --> T
    A --> T
    T -->|new gains| A
    T -->|new gains| S
    T -->|wiggle| S
```

### 1. Balancing
Two PID loops work together. The outer loop turns a speed error into a target tilt, because
the robot has to lean before it can speed up or slow down. The inner loop drives the wheels
to reach that tilt. A complementary filter combines the gyro (smooth, but drifts) with the
accelerometer (noisy, but doesn't drift).

### 2. Noticing that something changed
Once a second, the [gain tuner](firmware/core/gain_tuner.cpp) looks for two symptoms:

| Symptom | Meaning | Must last |
|---|---|---|
| Fast shaking | Gains too strong, e.g. the load was removed | 4 s |
| Rolling back and forth | Gains too weak, e.g. a load was added | 8 s |

Swaying needs longer because the robot also rolls for a few seconds after a push.

### 3. Measuring the load
Near upright, the robot behaves like this:

```
tilt acceleration = a * tilt + b * motor duty
```

`a` is how quickly it tips over and `b` is how strongly the motors can tip it back. A robot
standing still reveals neither, so it wiggles for 3.5 s. Each 60 ms window of data gives one
equation. The [load estimator](firmware/core/load_estimator.cpp) finds the best fit with least
squares, and also accounts for motor delay, friction, back-EMF and sensor offset.

### 4. Choosing new gains
A [2-8-4 neural network](firmware/core/gain_network.cpp) turns `(a, b)` into the four gains.
It gets the measured `b` and the `a` that is typical for it, because `b` can be measured much
more accurately. The network was trained in simulation with CMA-ES, an evolutionary search,
and scored on how well the whole robot balanced rather than on matching known gains.

### Safety
The motors stay off until the robot has been held upright for 0.5 s. They cut out when it
tips past 40°, an IMU read fails or the battery is low.

## What runs when

The firmware runs on FreeRTOS. Each job is its own task, and a more important task always
takes over from a less important one:

| Task | Priority | Runs | Job |
|---|---|---|---|
| `control` | 4 (highest) | every 5 ms, woken by the IMU | Balances the robot |
| `tuner` | 3 | when a new sample arrives | Watches for shaking or swaying, measures the load, picks gains |
| `monitor` | 2 | every 10 ms | Battery voltage, LED, buzzer, ultrasonic sensor |
| `display` | 1 (lowest) | about every 100 ms | KEY1, OLED, Bluetooth |

**Balancing.** The IMU interrupt only wakes the control task, which then does the work:

```
EXTI15_10_IRQHandler()                    IMU data-ready pin, every 5 ms
└─ balance_tick()                         wakes control_task()

control_task()
└─ controlStep()
   ├─ BalanceController::step()
   │  ├─ readImu(), readEncoders()
   │  ├─ ComplementaryFilter::update()    tilt
   │  ├─ speed Pid::update()              every 4th tick: target tilt
   │  ├─ angle Pid::update()              motor duty
   │  └─ setMotorPwm()
   └─ xQueueSend()                        this tick's sample, for the tuner
```

**Tuning.** The tuner sleeps until a sample arrives in the queue:

```
tuner_task()
├─ xQueueReceive()                        waits for the next sample
├─ GainTuner::addSample()
│  ├─ watch()                             shaking or swaying for too long?
│  └─ measure()                           only during a wiggle
│     ├─ LoadEstimator::addSample()       adds one equation
│     ├─ LoadEstimator::estimate()        at the end: solves for b
│     └─ networkGains()                   b -> four new gains
├─ useTunerGains()                        only if the gains changed
└─ setTargetSpeed()                       makes the robot wiggle, otherwise 0
```

The slow work, like drawing on the OLED, has the lowest priority, so it can't hold up the
balancing. If the IMU goes silent for 20 ms, the control task turns the motors off. All tasks
and the queue use static memory, so the RAM use is known at build time.

## Engineering challenges

- **Learning from almost no movement.** Estimating the load from normal balancing didn't work:
  a well-balanced robot barely moves. That's why it wiggles, and only when it needs to.
- **Wrong measurements on hardware.** The first wiggle gave a `b` that was clearly off on the
  real robot. I first used a correction factor, then found that a faster, stronger wiggle
  made it unnecessary.
- **Telling a push from a bad gain.** Both make the robot move. How long the movement lasts
  separates them better than how big it is.
- **Keeping the 200 Hz loop on time.** Balancing has the highest priority and passes its
  samples to the tuner through a queue. New gains are applied inside a short critical
  section, so the controller never sees a half-updated set.
- **Making the simulator honest.** It only became useful for tuning after I modelled the motor
  delay, small-signal motor response, gearbox friction and rolling resistance.

## Try the simulator

Needs Python 3.10+ and a C++ compiler (Visual Studio Build Tools, MinGW, `g++` or Xcode
command-line tools). The C++ is compiled automatically.

```bash
pip install -r requirements.txt
cd simulator
python sim.py                             # push the robot and change its gains live
python sim.py --mass 1.55 --height 0.30   # the same with the bottle on top
```

The interactive simulator uses fixed gains. To see the robot adapt, run
`python tests/test_gain_tuner.py`.

```bash
python tests/test_sim.py              # balancing, pushes, sensor failure, safety cut-off
python tests/test_load_estimator.py   # measuring the load
python tests/test_gain_network.py     # the network, and simulator against the real robot
python tests/test_gain_tuner.py       # the whole adaptation sequence
python eval_gain_network.py           # reproduces the results table
python train_gain_network.py          # retrains the network
```

## Run it on the robot

Built for the Yahboom STM32 balance car (STM32F103RCT6, MPU6050, two geared motors with
encoders). Yahboom's kit code isn't included here.

1. Download [FreeRTOS kernel V11.3.4](https://github.com/FreeRTOS/FreeRTOS-Kernel/tree/V11.3.4)
   and copy these into a new folder `firmware/freertos/`: `tasks.c`, `queue.c`, `list.c`, the
   `include` folder, and `port.c` and `portmacro.h` from `portable/GCC/ARM_CM3`.
2. Exclude three kit files from its Keil project: `USER/main.c`, `USER/stm32f10x_it.c` and
   `BSP/Delay/delay.c`. The versions here, and FreeRTOS, replace them.
3. Add all `.cpp` files from `firmware/core/`, all `.c` and `.cpp` files from
   `firmware/yahboom/`, and all `.c` files from `firmware/freertos/`.
4. Add `firmware/core`, `firmware/yahboom`, `firmware/freertos` and
   `firmware/freertos/include` to the include paths.
5. Call `balance_tick()` from the MPU6050 data-ready interrupt (200 Hz) in place of the kit's
   own control code.

To use another robot, implement the three functions in
[robot_hardware.h](firmware/core/robot_hardware.h): read the IMU, read the encoders, set the
motors. The robot's measurements, the simulator model and the network then need updating too.

## Repository layout

| Path | Contents |
|---|---|
| `firmware/core/` | Controller, filter, load estimator, gain network and tuner |
| `firmware/yahboom/` | Hardware layer and FreeRTOS tasks for the robot, plus motor test programs |
| `firmware/sim/` | Connects the same C++ to Python |
| `simulator/` | Physics, interactive simulator, training and evaluation |
| `simulator/tests/` | Automated tests |

## Limitations and next steps

- A load that causes only slight swaying isn't detected, so the robot keeps its current gains.
- The motor command isn't corrected for battery voltage yet, so the robot behaves slightly
  differently on low battery.
- The network was trained for loads up to 1.6 kg.
- Next: battery compensation.
