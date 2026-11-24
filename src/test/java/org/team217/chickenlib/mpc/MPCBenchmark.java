package org.team217.chickenlib.mpc;

/**
 * Measures solve times on the current machine. Run with: gradlew benchmark
 *
 * <p>Not a unit test because timing depends on the computer. To measure on robot hardware, run
 * the same loop inside robot code and log MPCSolution.solveTimeSeconds.
 */
public final class MPCBenchmark {
  /** Static utility class; not instantiable. */
  private MPCBenchmark() {}

  /**
   * Prints average and worst-case solve times for several horizons.
   *
   * @param args unused
   */
  public static void main(String[] args) {
    for (int horizon : new int[] {15, 25, 50}) {
      LinearMPC mpc = SimPlants.elevatorBuilder(horizon).build();
      double[] x = {0.0, 0.0};
      for (int i = 0; i < 2000; i++) { // JIT warm-up
        x = step(mpc, x, i);
      }
      double total = 0;
      double max = 0;
      long iters = 0;
      int maxIters = 0;
      int n = 2000;
      for (int i = 0; i < n; i++) {
        MPCSolution s = mpc.solve(x, new double[] {(i / 100) % 2 == 0 ? 1.0 : 0.2, 0});
        x = SimPlants.position(x, SimPlants.clamp12(s.firstInput(0)), 3.0, 0.15, 0.4, 0.0, false);
        total += s.solveTimeSeconds;
        max = Math.max(max, s.solveTimeSeconds);
        iters += s.iterations;
        maxIters = Math.max(maxIters, s.iterations);
      }
      System.out.printf(
          "horizon %2d (%d vars, %d rows): avg %.3f ms, max %.3f ms, avg %d iters, max %d iters%n",
          horizon, mpc.numVariables(), mpc.numConstraintRows(), 1000 * total / n, 1000 * max, iters / n, maxIters);
    }
  }

  /**
   * Runs one control step (used for JIT warm-up), alternating between two goals.
   *
   * @param mpc controller
   * @param x current state
   * @param i loop counter (selects the goal)
   * @return the next simulated state
   */
  private static double[] step(LinearMPC mpc, double[] x, int i) {
    MPCSolution s = mpc.solve(x, new double[] {(i / 100) % 2 == 0 ? 1.0 : 0.2, 0});
    return SimPlants.position(x, SimPlants.clamp12(s.firstInput(0)), 3.0, 0.15, 0.4, 0.0, false);
  }
}
