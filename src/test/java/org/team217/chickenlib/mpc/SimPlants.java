package org.team217.chickenlib.mpc;

/**
 * Simulated "real" mechanisms used by the tests. Their gains are passed in separately from the
 * controller's model, so tests can make the model deliberately wrong.
 */
public final class SimPlants {
  /** Control period used by all simulations (s). */
  public static final double DT = 0.02;

  /** Static utility class; not instantiable. */
  private SimPlants() {}

  /**
   * Clamps a voltage to the battery range.
   *
   * @param v voltage
   * @return v limited to -12..12
   */
  public static double clamp12(double v) {
    return Math.max(-12.0, Math.min(12.0, v));
  }

  /**
   * Simulates one control period of a position mechanism (RK4, 20 substeps).
   *
   * @param x state [position, velocity] at the start of the period
   * @param volts voltage applied for the whole period
   * @param kV true velocity gain
   * @param kA true acceleration gain
   * @param kG true gravity term
   * @param kS true static friction
   * @param cosineGravity true for an arm (gravity = kG cos(angle)), false for an elevator (kG)
   * @return state at the end of the period
   */
  public static double[] position(
      double[] x, double volts, double kV, double kA, double kG, double kS, boolean cosineGravity) {
    int sub = 20;
    double h = DT / sub;
    double p = x[0];
    double v = x[1];
    for (int i = 0; i < sub; i++) {
      double[] k1 = f(p, v, volts, kV, kA, kG, kS, cosineGravity);
      double[] k2 = f(p + h / 2 * k1[0], v + h / 2 * k1[1], volts, kV, kA, kG, kS, cosineGravity);
      double[] k3 = f(p + h / 2 * k2[0], v + h / 2 * k2[1], volts, kV, kA, kG, kS, cosineGravity);
      double[] k4 = f(p + h * k3[0], v + h * k3[1], volts, kV, kA, kG, kS, cosineGravity);
      p += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
      v += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
    }
    return new double[] {p, v};
  }

  /**
   * Position mechanism dynamics, with smoothed static friction.
   *
   * @param p position
   * @param v velocity
   * @param volts applied voltage
   * @param kV velocity gain
   * @param kA acceleration gain
   * @param kG gravity term
   * @param kS static friction
   * @param cosine whether gravity varies with cos(position)
   * @return derivative [velocity, acceleration]
   */
  private static double[] f(
      double p, double v, double volts, double kV, double kA, double kG, double kS, boolean cosine) {
    double gravity = cosine ? kG * Math.cos(p) : kG;
    double friction = kS * Math.tanh(v / 0.02);
    return new double[] {v, (volts - kV * v - gravity - friction) / kA};
  }

  /**
   * Simulates one control period of a flywheel.
   *
   * @param v speed at the start of the period
   * @param volts voltage applied for the whole period
   * @param kV true velocity gain
   * @param kA true acceleration gain
   * @param kS true static friction
   * @return speed at the end of the period
   */
  public static double velocity(double v, double volts, double kV, double kA, double kS) {
    int sub = 20;
    double h = DT / sub;
    for (int i = 0; i < sub; i++) {
      v += h * (volts - kV * v - kS * Math.tanh(v / 0.5)) / kA;
    }
    return v;
  }

  /**
   * Trapezoid profile state at a time (simple 1D version for tests).
   *
   * @param start start position
   * @param goal goal position
   * @param vMax cruise velocity
   * @param aMax acceleration
   * @param t time since the start (s)
   * @return [position, velocity] at time t
   */
  public static double[] trapezoid(double start, double goal, double vMax, double aMax, double t) {
    double dist = Math.abs(goal - start);
    double dir = Math.signum(goal - start);
    double tAccel = vMax / aMax;
    double dAccel = 0.5 * aMax * tAccel * tAccel;
    double vPeak = vMax;
    if (2 * dAccel > dist) {
      tAccel = Math.sqrt(dist / aMax);
      dAccel = 0.5 * dist;
      vPeak = aMax * tAccel;
    }
    double tCruise = (dist - 2 * dAccel) / vPeak;
    double tTotal = 2 * tAccel + tCruise;
    double p;
    double v;
    if (t <= 0) {
      p = 0;
      v = 0;
    } else if (t < tAccel) {
      p = 0.5 * aMax * t * t;
      v = aMax * t;
    } else if (t < tAccel + tCruise) {
      p = dAccel + vPeak * (t - tAccel);
      v = vPeak;
    } else if (t < tTotal) {
      double td = tTotal - t;
      p = dist - 0.5 * aMax * td * td;
      v = aMax * td;
    } else {
      p = dist;
      v = 0;
    }
    return new double[] {start + dir * p, dir * v};
  }

  /**
   * The elevator configuration used across tests (model gains kV=3.0, kA=0.15, kG=0.4, with
   * travel, speed and 80 A current limits).
   *
   * @param horizon MPC horizon
   * @return the configured builder
   */
  public static LinearMPC.Builder elevatorBuilder(int horizon) {
    LinearMPC.Builder b =
        MPCModels.position(3.0, 0.15, 0.4, DT)
            .horizon(horizon)
            .stateTolerances(0.02, Double.POSITIVE_INFINITY)
            .terminalWeightMultiplier(5.0)
            .inputTolerances(12.0)
            .inputRateTolerances(3.0)
            .stateLimits(MPCModels.POSITION, 0.0, 1.2)
            .stateLimits(MPCModels.VELOCITY, -2.0, 2.0);
    MPCModels.addCurrentLimit(b, MPCModels.VELOCITY, 3.0, 12.0 / 366.0, 80.0);
    return b;
  }
}
