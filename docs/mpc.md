# ChickenLib MPC (`org.team217.chickenlib.mpc`)

General-purpose **Model Predictive Control** for any FRC subsystem whose dynamics are (or can be made) linear: elevators, turrets, arms (with gravity feedforward), flywheels, rollers, drivetrain heading, and custom multi-input systems.

- **Pure Java, no extra dependencies.** It includes its own QP solver (OSQP-style ADMM), so there's no native code or JNI, and it runs on roboRIO, Systemcore, and in desktop simulation.
- **Built from SysId gains** (`kS`, `kV`, `kA`, `kG`), or from any WPILib `LinearSystem`.
- **Handles constraints:** voltage limits, travel limits, speed limits, and **motor current limits**.
- **Uses preview:** feed it a motion profile and it plans ahead instead of reacting late.
- **Offset-free tracking:** a disturbance estimator removes steady-state error from model mismatch or game piece loads.
- **Safe by default:** it validates every solve and falls back to a simple controller if anything is wrong.

---

## Contents

1. [What's in the package](#1-whats-in-the-package)
2. [Adding it to your robot project](#2-adding-it-to-your-robot-project)
3. [The 7-step recipe for any subsystem](#3-the-7-step-recipe-for-any-subsystem)
4. [Choosing a model](#4-choosing-a-model)
5. [Tuning](#5-tuning)
6. [Constraints](#6-constraints)
7. [References and preview](#7-references-and-preview)
8. [Safety: fallback, estimator, logging](#8-safety-fallback-estimator-logging)
9. [Performance and running on a background thread](#9-performance-and-running-on-a-background-thread)
10. [Custom and multi-input models](#10-custom-and-multi-input-models)
11. [Verified results](#11-verified-results)
12. [Troubleshooting](#12-troubleshooting)
13. [Limitations](#13-limitations)

---

## 1. What's in the package

```
ChickenLib/
  src/main/java/org/team217/chickenlib/mpc/
    LinearMPC.java                     core controller + builder (condensing, constraints, cost)
    QPSolver.java                      dense ADMM quadratic-program solver
    MPCModels.java                     ready-made models from SysId gains + current limit helper
    MPCController.java                 safe wrapper: fallback, estimator, timing stats
    InputDisturbanceEstimator.java     offset-free tracking ("integral action" without windup)
    AsyncMPC.java                      optional background-thread solver
    MPCSolution.java                   solve result (planned inputs, predicted states, status)
    DenseMath.java                     small matrix helpers (Cholesky, matrix exponential, ZOH)
    wpilib/
      MPCWpilib.java                   WPILib bridges: LinearSystem → MPC, DCMotor current limits
      ProfileReference.java            TrapezoidProfile → MPC reference with preview
      MPCMechanism.java                one-object integration for a subsystem (+ NetworkTables logging)
  src/examples/java/frc/robot/subsystems/   (not in the jar; compiled on every build so they stay current)
    ElevatorMPCSubsystem.java          elevator: profile, limits, current limit, gravity
    ArmMPCSubsystem.java               arm: cosine gravity as feedforward + linear MPC
    FlywheelMPCSubsystem.java          flywheel: fastest spin-up within a current limit
    PositionMechanismIO.java           hardware interface (TalonFX / SPARK examples in comments)
  src/test/java/org/team217/chickenlib/mpc/   JUnit simulation tests (gradlew test)
```

---

## 2. Adding it to your robot project

Install the ChickenLib vendordep (see the [main README](../README.md#installing-in-a-robot-project)), then import what you need:

```java
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCModels;
import org.team217.chickenlib.mpc.wpilib.MPCMechanism;
```

The example subsystems in `src/examples/` are a good starting point: copy one into your robot project's `subsystems` folder and change the constants.

---

## 3. The 7-step recipe for any subsystem

### Step 1: Characterize with SysId
Get `kS`, `kV`, `kA` (and `kG` for elevators/arms) in the **same units your encoder reports** (meters, radians, rotations).

### Step 2: Pick a model ([Section 4](#4-choosing-a-model))
```java
LinearMPC.Builder b = MPCModels.position(kV, kA, kG, 0.02);   // elevator
LinearMPC.Builder b = MPCModels.position(kV, kA, 0.0, 0.02);  // turret, or arm (+ cos feedforward)
LinearMPC.Builder b = MPCModels.velocity(kV, kA, 0.02);       // flywheel / roller
```

### Step 3: Set the horizon, weights and limits
```java
b.horizon(25)                                       // 25 x 20 ms = 0.5 s look-ahead
 .stateTolerances(0.01, 0.2)                        // "1 cm position error is big, 0.2 m/s velocity error is big"
 .inputTolerances(12.0)                             // "12 V of extra effort is big"
 .inputRateTolerances(3.0)                          // "3 V jump between loops is big" (smoothness)
 .stateLimits(MPCModels.POSITION, 0.0, 1.2)         // soft travel limits
 .stateLimits(MPCModels.VELOCITY, -2.0, 2.0);       // soft speed cap
MPCWpilib.addCurrentLimit(b, MPCModels.VELOCITY, DCMotor.getKrakenX60(1), gearRatio / drumRadius, 80.0);
LinearMPC mpc = b.build();
```

### Step 4: Write a fallback controller
A simple controller used only if the MPC result can't be trusted:
```java
MPCController.Fallback fallback = (x, ref) -> new double[] {pid.calculate(x[0], ref[0]) + kG};
```

### Step 5: Wrap it
```java
MPCMechanism mech = new MPCMechanism("Elevator", mpc, fallback, 0.1 /*estimator gain*/, 3.0 /*max disturbance V*/);
```

### Step 6: Call it every loop
```java
@Override
public void periodic() {
  if (!closedLoop || DriverStation.isDisabled()) { mech.disable(); return; }
  double[][] ref = profile.next(goal, 0.0);                       // reference with preview
  double volts = mech.calculate(new double[] {io.getPosition(), io.getVelocity()}, ref)[0];
  volts += kS * Math.signum(ref[1][1]);                           // nonlinear friction, outside the MPC
  io.setVoltage(MathUtil.clamp(volts, -12, 12));
}
```

### Step 7: Verify, then tune
Check the logged values (`Elevator/MPC/...`) in AdvantageScope or Elastic: `UsingFallback` should stay false, `SolveTimeMs` small, `Disturbance` small and steady. Then tune using [Section 5](#5-tuning).

---

## 4. Choosing a model

| Mechanism | Model | States | Notes |
|---|---|---|---|
| **Elevator** | `MPCModels.position(kV, kA, kG, dt)` | [position, velocity] | Gravity is constant, so the system is exactly linear |
| **Turret / horizontal slide / heading** | `MPCModels.position(kV, kA, 0, dt)` | [position, velocity] | No gravity |
| **Arm / pivot / wrist** | `MPCModels.position(kV, kA, 0, dt)` + `kG*cos(angle)` added to the output | [angle, ang. velocity] | Gravity is nonlinear, so it's cancelled with feedforward. The estimator absorbs leftover error. |
| **Flywheel / roller / intake** | `MPCModels.velocity(kV, kA, dt)` | [velocity] | |
| **Anything from WPILib** | `MPCWpilib.fromLinearSystem(LinearSystemId.xxx(...), dt)` | per system | Elevator, DC motor, drivetrain, custom |
| **Custom / multi-input** | `LinearMPC.fromContinuous(A, B, c, dt)` | anything | See [Section 10](#10-custom-and-multi-input-models) |

**Static friction (kS) always goes outside the MPC** as `kS * signum(planned velocity)`, because it's nonlinear.

---

## 5. Tuning

The cost has three parts. You set each with **tolerances** (Bryson's rule, the same as WPILib's LQR: weight = 1/tolerance²). Think of a tolerance as "how big an error I'd call large".

| Setting | Meaning | Smaller value → |
|---|---|---|
| `stateTolerances(pos, vel)` | Tracking error you consider large | More aggressive tracking of that state |
| `inputTolerances(volts)` | Extra effort you consider large | More conservative (less voltage) |
| `inputRateTolerances(volts)` | Voltage change per loop you consider large | Smoother, less jerky |
| `terminalWeightMultiplier(m)` | Extra weight on the final predicted state | Settles more decisively at the goal |
| `horizon(N)` | Look-ahead steps (× dt) | Longer: sees further ahead but costs more time |

**Where to start:**
1. Position mechanism following a profile: `stateTolerances(1 cm, 0.2 m/s)`, `inputTolerances(12)`, `inputRateTolerances(3)`, `horizon(25)`.
2. Raw step goals (no profile): set the velocity tolerance to `Double.POSITIVE_INFINITY` ("don't care") and use `terminalWeightMultiplier(5)`. A profile is still recommended.
3. Too slow or sluggish: lower the position tolerance.
4. Oscillating or jerky: raise `inputRateTolerances` weight (lower the value), or raise the position tolerance.
5. Horizon: roughly the time for one full move, but 0.3–0.6 s is usually plenty. Longer is rarely better and costs solve time.

**Disturbance estimator gain** (the 4th argument of `MPCMechanism`): 0.1 is a good default. Higher removes steady-state error faster but causes more overshoot on aggressive moves. Set it to 0 to disable it.

---

## 6. Constraints

| Constraint | Method | Hard or soft |
|---|---|---|
| Input (voltage) limits | `inputLimits(min, max)` | **Hard** (default ±12 V in the models) |
| Input change per step | `inputRateLimits(maxChange)` | **Hard** |
| State limits (travel, speed) | `stateLimits(index, min, max)` | **Soft** by default |
| Motor current | `MPCModels.addCurrentLimit(...)` / `MPCWpilib.addCurrentLimit(...)` | **Hard** |
| Anything linear in states + inputs | `linearConstraint(stateCoeffs, inputCoeffs, lo, hi[, soft])` | Hard by default |

**Soft vs. hard:** a soft constraint may be violated (at a very high cost) only when it's impossible not to. For example, if the elevator was bumped above its limit, a hard state limit would make the problem unsolvable, while a soft one lets the controller recover smoothly. `MPCSolution.maxSlack` (logged as `MaxSlack`) shows how far outside a soft limit the plan is. References are automatically clamped inside state limits.

**Current limits** use the fact that motor current ≈ (V − kE·velocity)/R, which is linear. Sanity check your gearing:
```java
System.out.println(MPCWpilib.backEmfPerUnit(DCMotor.getKrakenX60(1), gearRatio / drumRadius));
```
This should be **close to (slightly below) your SysId kV**. If it's very different, the gearing or units are wrong, and the current limit will either do nothing or cripple the mechanism.

**Supply (battery/breaker) current** isn't directly limited. The stator limit enforced here is what protects motors and controls acceleration. Keep your motor controller's supply current limit configured as usual.

---

## 7. References and preview

The reference is an array of rows, `ref[k] = state you want at step k` (k = 0..N). Fewer rows are padded with the last row.

| Reference | How | Behavior |
|---|---|---|
| Constant goal | `new double[] {goal, 0}` | Works, but with model error expect some overshoot on big moves |
| **Motion profile (recommended)** | `ProfileReference.next(goal, 0)` | Smooth, previewed: the MPC starts braking before it needs to |
| Moving target (turret aiming, shoot-on-the-move) | Fill rows with predicted target states | Leads the target instead of lagging |

In tests, preview cut turret tracking error on a moving target from 0.088 rad to 0.001 rad (see [Section 11](#11-verified-results)).

---

## 8. Safety: fallback, estimator, logging

**Fallback.** `MPCController` switches to your fallback for that loop if the solver throws, returns NaN, or stops far from converged. It's counted in `FallbackCount`. A healthy system shows 0.

**Disable handling.** Call `mechanism.disable()` (or `controller.reset()`) whenever the MPC isn't in control: robot disabled, manual mode, homing, SysId. This clears warm-start and estimator history so it doesn't resume with stale data.

**Estimator.** `Disturbance` (logged) is the extra voltage the estimator thinks the real mechanism needs compared to the model. Small and steady is healthy. Large or growing means the SysId gains are off, something is binding, or a sensor is wrong.

**Logged values** (`<Name>/MPC/...` in NetworkTables): `Input`, `UsingFallback`, `Status`, `FallbackCount`, `SolveTimeMs`, `MaxSolveTimeMs`, `Iterations`, `MaxSlack`, `Disturbance`, `ReferenceNow`, `PredictedNext`.

---

## 9. Performance and running on a background thread

Measured on a desktop JVM (elevator with position, velocity and current limits):

| Horizon | QP size | Average | Worst case |
|---|---|---|---|
| 25 (0.5 s) | 27 variables, 152 rows | 0.12 ms | 1.8 ms |
| 50 (1.0 s) | 52 variables, 302 rows | 0.37 ms | 6.5 ms |

The robot controller is slower than a desktop. **This hasn't been measured on a roboRIO or Systemcore yet.** Log `SolveTimeMs` / `MaxSolveTimeMs` on the real hardware. Expect a few times slower on Systemcore and much slower on a roboRIO 2. Run `gradlew benchmark` to measure solve times on any computer.

Ways to bound worst-case time:
- Keep the horizon around 20–30.
- Cap iterations: `QPSolver.Settings s = new QPSolver.Settings(); s.maxIterations = 300; builder.solverSettings(s);`. The solver returns its best answer so far, which is usually fine, and the safety check still applies.
- Run it on a background thread with `AsyncMPC` (Systemcore has spare cores):

```java
AsyncMPC async = new AsyncMPC(mpc, "ElevatorMPC");
// in periodic():
async.submit(state, reference, lastInput, disturbance);
double volts = async.getInput(0.06)                       // plan must be < 60 ms old
                    .map(u -> u[0])
                    .orElseGet(() -> fallback.calculate(state, reference[0])[0]);
```
If the newest plan is one step old, `getInput` automatically returns the input planned for *now*.

---

## 10. Custom and multi-input models

Any linear system works: `dx/dt = A x + B u + c`. For example, two motors driving a differential wrist (pitch and roll), with inputs [left V, right V] and states [pitch, pitch vel, roll, roll vel]:

```java
double[][] A = {{0,1,0,0},{0,-kVp/kAp,0,0},{0,0,0,1},{0,0,0,-kVr/kAr}};
double[][] B = {{0,0},{0.5/kAp,0.5/kAp},{0,0},{0.5/kAr,-0.5/kAr}};
LinearMPC mpc = LinearMPC.fromContinuous(A, B, null, 0.02)
    .horizon(20)
    .stateTolerances(0.02, 1.0, 0.02, 1.0)
    .inputTolerances(12, 12)
    .inputLimits(-12, 12)
    .stateLimits(0, -1.0, 1.5)   // pitch range
    .build();
```

Or from WPILib: `MPCWpilib.fromLinearSystem(LinearSystemId.createElevatorSystem(motor, mass, radius, gearing), 0.02)`.

Coupled constraints work too. For example, "pitch + roll ≤ 2 rad" is `linearConstraint(new double[]{1,0,1,0}, new double[]{0,0}, Double.NEGATIVE_INFINITY, 2.0, true)`. It's soft because it involves only states.

---

## 11. Verified results

All results are from the JUnit tests (`gradlew test`). The simulated "real" mechanisms have gains **10–20% different from the controller's model plus unmodeled static friction**, unless marked as a perfect model.

| Test | Result |
|---|---|
| QP solver vs. exact solution (unconstrained) | Error 1.6e-9 |
| QP solver on 200 random constrained problems | 200/200 converged; worst optimality (KKT) error 2.5e-6 |
| Elevator follows profile, **perfect model** (math check) | Tracking error 0.4 mm, no overshoot |
| Elevator follows profile, 10–20% model error | Tracking error 4.3 mm, overshoot 3.4 mm, settles within 0.1 mm |
| Elevator raw step 0 → 1 m → 0.2 m, 80 A limit | Overshoot ~2 cm, settles within 5 mm, travel/speed limits held, current 84 A (model error) |
| Elevator starting **past** its soft limit | Recovered to goal, no fallback |
| Flywheel 0 → 80 rps, 60 A limit | At speed in 0.82 s, holds ±0.5 rps, current 63 A (model error) |
| Turret tracking a moving target | RMS error 0.001 rad with preview vs. 0.088 rad without |
| Arm with cosine gravity (feedforward) | Settles within 0.001 rad, overshoot 0.02 rad |
| WPILib `LinearSystemId` model vs. built-in model | Identical |
| Elevator with WPILib `TrapezoidProfile` + Kraken current limit | Settles exactly, overshoot 2.4 mm, no fallbacks |

These are **simulation** results. Verify on your hardware, starting at low speed with the fallback ready.

---

## 12. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `UsingFallback` true often | Solver hitting the iteration cap with large error | Check units; reduce horizon; raise `maxIterations`; check `Status` text |
| Mechanism very slow, lags the profile | Current limit too tight, or gearing inconsistent with kV | Check `backEmfPerUnit` ≈ kV; raise the current limit; slow the profile |
| Steady-state error | Estimator off, or its gain too low | Use estimator gain ~0.1 |
| Overshoot on big moves | Raw step goals with model error | Use `ProfileReference`; lower the estimator gain; re-run SysId |
| Oscillation / chatter | Weights too aggressive, or noisy velocity | Raise the position tolerance; lower `inputRateTolerances`; filter velocity |
| `Disturbance` large or growing | Wrong gains, binding, wrong units | Re-run SysId; check mechanics and conversions |
| `MaxSlack` > 0 during normal moves | Profile asks for more than the limits allow | Make profile constraints a bit below the state limits |
| Solve time high on robot | Horizon too long / many constraints | Horizon 20–25; cap iterations; `AsyncMPC` |

---

## 13. Limitations

- **Linear models only.** Nonlinear effects (arm gravity, static friction) must be handled with feedforward, as in the examples. Swerve path following or other strongly nonlinear problems need a nonlinear MPC (not included).
- **Dense solver.** Designed for FRC-sized problems (tens of variables). Very long horizons or many inputs get slow.
- **Not yet hardware-tested.** Everything above is verified in simulation against intentionally wrong models. Validate on the real mechanism with logging on and a known-good fallback.
- **Fixed timestep.** The model is discretized at the `dt` you give (usually 0.02 s). Call it once per loop at that rate.
