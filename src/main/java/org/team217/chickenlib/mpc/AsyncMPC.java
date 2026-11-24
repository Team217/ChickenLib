package org.team217.chickenlib.mpc;

import java.util.Optional;

/**
 * Runs a {@link LinearMPC} on its own background thread so a slow solve can never delay the main
 * robot loop. Useful for larger problems (long horizons, several inputs) on Systemcore's extra
 * cores.
 *
 * <p>Each loop the robot code calls {@link #submit} with the latest measurement and then {@link
 * #getInput} to fetch the newest finished plan. If the plan was computed from a measurement a
 * little in the past, the input for the matching future step is returned, so a plan that is one
 * step old still applies the right command. If no plan is fresh enough, {@link #getInput} returns
 * empty and the caller must use its fallback.
 *
 * <p>The LinearMPC passed in is owned by this object; don't use it from other threads.
 */
public final class AsyncMPC implements AutoCloseable {

  /**
   * One solve request from the robot loop.
   *
   * @param x measured state
   * @param ref reference trajectory
   * @param prevInput input applied last loop, or null
   * @param disturbance disturbance estimate, or null
   * @param timeNanos when the measurement was submitted (System.nanoTime)
   */
  private record Request(double[] x, double[][] ref, double[] prevInput, double[] disturbance, long timeNanos) {}

  /**
   * A finished plan.
   *
   * @param solution the plan
   * @param requestTimeNanos when the measurement it was planned from was submitted
   */
  private record Published(MPCSolution solution, long requestTimeNanos) {}

  /** The controller (only used by the background thread). */
  private final LinearMPC mpc;
  /** The background solver thread. */
  private final Thread thread;
  /** Guards {@link #pending}. */
  private final Object lock = new Object();
  /** Newest request not yet picked up by the solver thread, or null. */
  private Request pending;
  /** Newest finished plan, or null. */
  private volatile Published latest;
  /** Cleared by {@link #close()} to stop the thread. */
  private volatile boolean running = true;
  /** Last exception thrown while solving, or null. */
  private volatile Throwable lastError;

  /**
   * Starts the background solver thread.
   *
   * @param mpc controller to run (owned by this object from now on)
   * @param threadName name for the background thread
   */
  public AsyncMPC(LinearMPC mpc, String threadName) {
    this.mpc = mpc;
    this.thread = new Thread(this::run, threadName);
    this.thread.setDaemon(true);
    this.thread.start();
  }

  /**
   * Hands the newest measurement and reference to the solver thread (non-blocking). If the thread
   * is still busy, only the newest request is kept.
   *
   * @param measuredState state now
   * @param referenceTrajectory reference rows for steps 0..N
   * @param previousInput input applied last loop, or null
   * @param disturbance disturbance estimate, or null
   */
  public void submit(double[] measuredState, double[][] referenceTrajectory, double[] previousInput, double[] disturbance) {
    Request r =
        new Request(
            measuredState.clone(),
            deepCopy(referenceTrajectory),
            previousInput == null ? null : previousInput.clone(),
            disturbance == null ? null : disturbance.clone(),
            System.nanoTime());
    synchronized (lock) {
      pending = r;
      lock.notifyAll();
    }
  }

  /**
   * Returns the input to apply now from the newest plan. If the plan is a few steps old, the input
   * planned for the current step is returned.
   *
   * @param maxAgeSeconds oldest plan to accept
   * @return the input to apply, or empty if no plan is fresh enough (use your fallback)
   */
  public Optional<double[]> getInput(double maxAgeSeconds) {
    Published p = latest;
    if (p == null) {
      return Optional.empty();
    }
    double age = (System.nanoTime() - p.requestTimeNanos) * 1e-9;
    if (age > maxAgeSeconds) {
      return Optional.empty();
    }
    int step = (int) Math.floor(age / mpc.dtSeconds());
    return Optional.of(p.solution.inputAt(step));
  }

  /**
   * Returns the newest finished plan.
   *
   * @return the newest solution, or null before the first solve
   */
  public MPCSolution latestSolution() {
    Published p = latest;
    return p == null ? null : p.solution;
  }

  /**
   * Returns the last exception thrown by the solver thread.
   *
   * @return the exception, or null if none
   */
  public Throwable lastError() {
    return lastError;
  }

  /** Solver thread loop: waits for a request, solves it, publishes the result. */
  private void run() {
    while (running) {
      Request r;
      synchronized (lock) {
        while (running && pending == null) {
          try {
            lock.wait(100);
          } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return;
          }
        }
        r = pending;
        pending = null;
      }
      if (r == null) {
        continue;
      }
      try {
        MPCSolution sol = mpc.solve(r.x, r.ref, null, r.prevInput, r.disturbance);
        latest = new Published(sol, r.timeNanos);
      } catch (RuntimeException e) {
        lastError = e;
        mpc.reset();
      }
    }
  }

  /** Stops the background thread. */
  @Override
  public void close() {
    running = false;
    synchronized (lock) {
      lock.notifyAll();
    }
    thread.interrupt();
  }

  /**
   * Deep-copies a matrix so the robot loop can't change a request after submitting it.
   *
   * @param m matrix to copy
   * @return an independent copy
   */
  private static double[][] deepCopy(double[][] m) {
    double[][] c = new double[m.length][];
    for (int i = 0; i < m.length; i++) {
      c[i] = m[i].clone();
    }
    return c;
  }
}
