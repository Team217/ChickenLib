package org.team217.chickenlib.mpc;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.team217.chickenlib.mpc.SimPlants.DT;
import static org.team217.chickenlib.mpc.SimPlants.clamp12;

import java.util.Optional;
import org.junit.jupiter.api.Test;

/**
 * Closed-loop simulations. Unless a test says "perfect model", the simulated mechanism's gains are
 * 10-20% different from the controller's model and it has static friction the model lacks.
 */
class LinearMPCTest {
  /** Disturbance estimator gain used in every test (the recommended default). */
  private static final double ESTIMATOR_GAIN = 0.1;

  // Simulated "true" elevator: model is kV=3.0, kA=0.15, kG=0.4 (see SimPlants.elevatorBuilder)
  /** True velocity gain (model: 3.0). */
  private static final double KV_TRUE = 3.1;
  /** True acceleration gain (model: 0.15). */
  private static final double KA_TRUE = 0.165;
  /** True gravity (model: 0.4). */
  private static final double KG_TRUE = 0.5;
  /** True static friction (not in the model). */
  private static final double KS_TRUE = 0.15;
  /** Static friction feedforward the controller adds (its kS estimate). */
  private static final double KS_FF = 0.12;

  /** Raw step goals: travel, speed and current limits hold, and it settles within 5 mm. */
  @Test
  void elevatorStepRespectsLimitsAndSettles() {
    LinearMPC mpc = SimPlants.elevatorBuilder(25).build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 4.0));
    double resistance = 12.0 / 366.0;
    double[] x = {0.0, 0.0};
    double maxPos = 0;
    double maxVel = 0;
    double maxCurrent = 0;
    double overshoot = 0;
    for (int step = 0; step < 200; step++) {
      double t = step * DT;
      double goal = t < 2.0 ? 1.0 : 0.2;
      MPCController.Output out = ctrl.calculate(x, new double[] {goal, 0.0});
      double applied = clamp12(out.input(0) + KS_FF * Math.signum(out.solution.predictedState(1)[1]));
      maxCurrent = Math.max(maxCurrent, Math.abs((applied - 3.0 * x[1]) / resistance));
      x = SimPlants.position(x, applied, KV_TRUE, KA_TRUE, KG_TRUE, KS_TRUE, false);
      maxPos = Math.max(maxPos, x[0]);
      maxVel = Math.max(maxVel, Math.abs(x[1]));
      if (t < 2.0) {
        overshoot = Math.max(overshoot, x[0] - 1.0);
      }
      if (Math.abs(t - 1.8) < 1e-9) {
        assertEquals(1.0, x[0], 0.005, "settled at 1.0 m");
      }
    }
    assertEquals(0.2, x[0], 0.005, "settled at 0.2 m");
    assertEquals(0, ctrl.fallbackCount(), "no fallbacks");
    assertTrue(maxPos <= 1.205, "travel limit held, max " + maxPos);
    assertTrue(maxVel <= 2.2, "speed limit held, max " + maxVel);
    assertTrue(maxCurrent <= 96, "current near the 80 A limit despite model error, max " + maxCurrent);
    assertTrue(overshoot < 0.025, "overshoot " + overshoot);
  }

  /** Math sanity check: with an exact model, profile tracking is within 1 mm. */
  @Test
  void profileTrackingIsExactWithPerfectModel() {
    double[] result = runProfiledElevator(true);
    assertTrue(result[0] < 0.001, "tracking error " + result[0]);
    assertTrue(result[1] < 0.001, "overshoot " + result[1]);
    assertEquals(1.0, result[2], 0.003);
  }

  /** With 10-20% model error and friction, profile tracking stays within 1.5 cm. */
  @Test
  void profileTrackingWithModelError() {
    double[] result = runProfiledElevator(false);
    assertTrue(result[0] < 0.015, "tracking error " + result[0]);
    assertTrue(result[1] < 0.01, "overshoot " + result[1]);
    assertEquals(1.0, result[2], 0.003);
  }

  /**
   * Runs the elevator through a 0 to 1 m trapezoid profile.
   *
   * @param perfect true to simulate the exact model (no friction); false for the "true" elevator
   * @return {max tracking error, overshoot, final position}
   */
  private static double[] runProfiledElevator(boolean perfect) {
    LinearMPC mpc =
        MPCModels.position(3.0, 0.15, 0.4, DT)
            .horizon(25)
            .stateTolerances(0.01, 0.2)
            .inputTolerances(12.0)
            .inputRateTolerances(3.0)
            .stateLimits(MPCModels.POSITION, 0.0, 1.2)
            .stateLimits(MPCModels.VELOCITY, -2.0, 2.0)
            .build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 4.0));
    double[] x = {0.0, 0.0};
    double overshoot = 0;
    double maxErr = 0;
    for (int step = 0; step < 100; step++) {
      double t = step * DT;
      double[][] ref = new double[26][];
      for (int k = 0; k <= 25; k++) {
        ref[k] = SimPlants.trapezoid(0.0, 1.0, 1.8, 8.0, t + k * DT);
      }
      MPCController.Output out = ctrl.calculate(x, ref);
      double ks = perfect ? 0.0 : KS_FF;
      double applied = clamp12(out.input(0) + ks * Math.signum(ref[1][1]));
      x =
          perfect
              ? SimPlants.position(x, applied, 3.0, 0.15, 0.4, 0.0, false)
              : SimPlants.position(x, applied, KV_TRUE, KA_TRUE, KG_TRUE, KS_TRUE, false);
      overshoot = Math.max(overshoot, x[0] - 1.0);
      maxErr = Math.max(maxErr, Math.abs(x[0] - SimPlants.trapezoid(0.0, 1.0, 1.8, 8.0, t + DT)[0]));
    }
    return new double[] {maxErr, overshoot, x[0]};
  }

  /** Regression test: with an exact model the estimator must not invent a disturbance. */
  @Test
  void estimatorStaysNearZeroWithPerfectModel() {
    LinearMPC mpc = MPCModels.position(3.0, 0.15, 0.4, DT).horizon(25).stateTolerances(0.01, 0.2).build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 4.0));
    double[] x = {0, 0};
    double maxD = 0;
    for (int step = 0; step < 100; step++) {
      double t = step * DT;
      double[][] ref = new double[26][];
      for (int k = 0; k <= 25; k++) {
        ref[k] = SimPlants.trapezoid(0.0, 1.0, 1.8, 8.0, t + k * DT);
      }
      x = SimPlants.position(x, ctrl.calculate(x, ref).input(0), 3.0, 0.15, 0.4, 0.0, false);
      maxD = Math.max(maxD, Math.abs(ctrl.disturbanceEstimate()[0]));
    }
    assertTrue(maxD < 0.01, "estimator invented a disturbance of " + maxD + " V");
  }

  /** Starting above a soft limit (bumped) is handled without the fallback and reported as slack. */
  @Test
  void recoversFromStartingPastSoftLimit() {
    LinearMPC mpc = SimPlants.elevatorBuilder(25).build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 4.0));
    double[] x = {1.3, 0.0}; // bumped above the 1.2 m soft limit
    double firstSlack = -1;
    for (int step = 0; step < 100; step++) {
      MPCController.Output out = ctrl.calculate(x, new double[] {1.0, 0.0});
      if (step == 0) {
        firstSlack = out.solution.maxSlack;
      }
      double applied = clamp12(out.input(0) + KS_FF * Math.signum(out.solution.predictedState(1)[1]));
      x = SimPlants.position(x, applied, KV_TRUE, KA_TRUE, KG_TRUE, KS_TRUE, false);
    }
    assertEquals(0, ctrl.fallbackCount());
    assertTrue(firstSlack > 0, "violation should be reported through maxSlack");
    assertEquals(1.0, x[0], 0.01);
  }

  /** Flywheel reaches 80 rps quickly while respecting a 60 A current limit. */
  @Test
  void flywheelSpinsUpWithinCurrentLimit() {
    double kV = 0.12;
    double resistance = 12.0 / 366.0;
    LinearMPC.Builder b = MPCModels.velocity(kV, 0.015, DT).horizon(20).stateTolerances(1.0).inputTolerances(12.0);
    MPCModels.addCurrentLimit(b, MPCModels.FLYWHEEL_VELOCITY, kV, resistance, 60.0);
    LinearMPC mpc = b.build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 3.0));
    double[] x = {0.0};
    double maxCurrent = 0;
    double reachTime = -1;
    for (int step = 0; step < 150; step++) {
      double applied = clamp12(ctrl.calculate(x, new double[] {80.0}).input(0) + 0.1);
      maxCurrent = Math.max(maxCurrent, Math.abs((applied - kV * x[0]) / resistance));
      x[0] = SimPlants.velocity(x[0], applied, 0.125, 0.017, 0.1);
      if (reachTime < 0 && Math.abs(x[0] - 80) < 1.0) {
        reachTime = (step + 1) * DT;
      }
    }
    assertTrue(reachTime > 0 && reachTime < 2.0, "reach time " + reachTime);
    assertEquals(80.0, x[0], 0.5);
    assertTrue(maxCurrent <= 72, "current near the 60 A limit despite model error, max " + maxCurrent);
  }

  /** Giving the MPC the future reference (preview) at least halves turret tracking error. */
  @Test
  void previewImprovesMovingTargetTracking() {
    double withPreview = runTurret(true);
    double without = runTurret(false);
    assertTrue(withPreview < 0.5 * without, "with " + withPreview + " vs without " + without);
  }

  /**
   * Tracks a 0.5 Hz sine with a turret.
   *
   * @param preview true to pass the future reference; false to pass only the current target
   * @return RMS tracking error (rad) after the first second
   */
  private static double runTurret(boolean preview) {
    LinearMPC mpc = MPCModels.position(1.0, 0.05, 0.0, DT).horizon(20).stateTolerances(0.01, 0.5).build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 2.0));
    double w = 2 * Math.PI * 0.5;
    double[] x = {0, 0};
    double sumSq = 0;
    int count = 0;
    for (int step = 0; step < 250; step++) {
      double t = step * DT;
      double[][] ref;
      if (preview) {
        ref = new double[21][];
        for (int k = 0; k <= 20; k++) {
          double tk = t + k * DT;
          ref[k] = new double[] {Math.sin(w * tk), w * Math.cos(w * tk)};
        }
      } else {
        ref = new double[][] {{Math.sin(w * t), 0.0}};
      }
      x = SimPlants.position(x, clamp12(ctrl.calculate(x, ref).input(0)), 1.05, 0.055, 0.0, 0.05, false);
      if (t > 1.0) {
        double e = x[0] - Math.sin(w * (t + DT));
        sumSq += e * e;
        count++;
      }
    }
    return Math.sqrt(sumSq / count);
  }

  /** Arm: cosine gravity as feedforward plus linear MPC settles within 0.005 rad. */
  @Test
  void armWithGravityFeedforward() {
    LinearMPC mpc =
        MPCModels.position(1.5, 0.08, 0.0, DT)
            .horizon(25)
            .stateTolerances(0.01, Double.POSITIVE_INFINITY)
            .inputRateTolerances(3.0)
            .stateLimits(MPCModels.VELOCITY, -4.0, 4.0)
            .build();
    MPCController ctrl =
        new MPCController(mpc, (x, ref) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, ESTIMATOR_GAIN, 3.0));
    double[] x = {0.0, 0.0};
    double overshoot = 0;
    for (int step = 0; step < 150; step++) {
      MPCController.Output out = ctrl.calculate(x, new double[] {1.2, 0.0});
      double ff = 0.6 * Math.cos(x[0]) + 0.1 * Math.signum(out.solution.predictedState(1)[1]);
      x = SimPlants.position(x, clamp12(out.input(0) + ff), 1.6, 0.09, 0.7, 0.12, true);
      overshoot = Math.max(overshoot, x[0] - 1.2);
    }
    assertEquals(1.2, x[0], 0.005);
    assertTrue(overshoot < 0.03, "overshoot " + overshoot);
  }

  /** Two inputs with a coupled constraint (pitch + roll limit) are held exactly. */
  @Test
  void multiInputCoupledConstraint() {
    // Differential wrist: inputs [left, right] volts, states [pitch, pitch vel, roll, roll vel]
    double kVp = 1.2;
    double kAp = 0.05;
    double kVr = 1.0;
    double kAr = 0.04;
    double[][] a = {{0, 1, 0, 0}, {0, -kVp / kAp, 0, 0}, {0, 0, 0, 1}, {0, 0, 0, -kVr / kAr}};
    double[][] b = {{0, 0}, {0.5 / kAp, 0.5 / kAp}, {0, 0}, {0.5 / kAr, -0.5 / kAr}};
    LinearMPC mpc =
        LinearMPC.fromContinuous(a, b, null, DT)
            .horizon(20)
            .stateTolerances(0.02, 1.0, 0.02, 1.0)
            .inputTolerances(12, 12)
            .inputLimits(-12, 12)
            .linearConstraint(new double[] {1, 0, 1, 0}, new double[] {0, 0}, Double.NEGATIVE_INFINITY, 2.0, true)
            .build();
    double[] x = {0, 0, 0, 0};
    for (int i = 0; i < 150; i++) {
      x = mpc.solve(x, new double[] {1.2, 0, 1.2, 0}).predictedState(1);
    }
    assertEquals(2.0, x[0] + x[2], 0.01, "pitch + roll held at the 2.0 rad limit");
    assertEquals(x[0], x[2], 0.01, "limit shared evenly between equal-weight axes");
  }

  /** A solver exception (bad input size) switches to the fallback. */
  @Test
  void fallbackUsedWhenSolverThrows() {
    LinearMPC mpc = MPCModels.position(3.0, 0.15, 0.0, DT).build();
    MPCController ctrl = new MPCController(mpc, (x, ref) -> new double[] {4.2});
    MPCController.Output out = ctrl.calculate(new double[] {0, 0, 0}, new double[] {1, 0}); // wrong size
    assertTrue(out.usedFallback);
    assertEquals(4.2, out.input(0), 1e-12);
    assertEquals(1, ctrl.fallbackCount());
  }

  /**
   * The background solver returns a fresh, sensible plan.
   *
   * @throws InterruptedException if interrupted while waiting
   */
  @Test
  void asyncReturnsFreshPlan() throws InterruptedException {
    try (AsyncMPC async = new AsyncMPC(SimPlants.elevatorBuilder(25).build(), "mpc-test")) {
      async.submit(new double[] {0, 0}, new double[][] {{1.0, 0}}, null, null);
      Optional<double[]> u = Optional.empty();
      long deadline = System.nanoTime() + 2_000_000_000L;
      while (u.isEmpty() && System.nanoTime() < deadline) {
        u = async.getInput(0.5);
        Thread.sleep(1);
      }
      assertTrue(u.isPresent(), "no plan within 2 s");
      assertTrue(u.get()[0] > 0, "should command upward");
    }
  }
}
