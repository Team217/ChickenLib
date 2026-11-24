// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Modified for ChickenLib (Team 217): tuning mode is a runtime setting instead of a robot
// constant, and dashboard entries are created lazily so the setting can be changed at any time.

package org.team217.chickenlib.logging;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number that can be tuned live from the dashboard (under {@code /Tuning/...}) while tuning mode
 * is on, and is fixed at its default value otherwise.
 *
 * <p>Turn tuning mode on once at startup, e.g. in the Robot constructor:
 *
 * <pre>{@code
 * LoggedTunableNumber.setTuningMode(Constants.SystemConstants.kDebug);
 * }</pre>
 *
 * <p>Requires AdvantageKit.
 */
public class LoggedTunableNumber implements DoubleSupplier {
  /** Dashboard table that all tunable numbers are published under. */
  private static final String TABLE_KEY = "/Tuning";
  /** Whether tuning mode is on (shared by all tunable numbers). */
  private static boolean tuningMode = false;

  /** Full dashboard key, including the /Tuning prefix. */
  private final String key;
  /** Whether a default value has been set. */
  private boolean hasDefault = false;
  /** Value used when not tuning (and the initial dashboard value). */
  private double defaultValue;
  /** Dashboard entry, created when tuning mode is on. */
  private LoggedNetworkNumber dashboardNumber;
  /** Last value seen by each caller of {@link #hasChanged(int)}, keyed by caller id. */
  private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

  /**
   * Turns tuning mode on or off for every tunable number. When off (the default, and what you want
   * at competition), numbers always return their defaults and nothing is published.
   *
   * @param enabled true to read values from the dashboard
   */
  public static void setTuningMode(boolean enabled) {
    tuningMode = enabled;
  }

  /**
   * Returns whether tuning mode is on.
   *
   * @return true if values are read from the dashboard
   */
  public static boolean isTuningMode() {
    return tuningMode;
  }

  /**
   * Create a new LoggedTunableNumber
   *
   * @param dashboardKey Key on dashboard
   */
  public LoggedTunableNumber(String dashboardKey) {
    this.key = TABLE_KEY + "/" + dashboardKey;
  }

  /**
   * Create a new LoggedTunableNumber with the default value
   *
   * @param dashboardKey Key on dashboard
   * @param defaultValue Default value
   */
  public LoggedTunableNumber(String dashboardKey, double defaultValue) {
    this(dashboardKey);
    initDefault(defaultValue);
  }

  /**
   * Set the default value of the number. The default value can only be set once.
   *
   * @param defaultValue The default value
   */
  public void initDefault(double defaultValue) {
    if (!hasDefault) {
      hasDefault = true;
      this.defaultValue = defaultValue;
      if (tuningMode) {
        dashboardNumber = new LoggedNetworkNumber(key, defaultValue);
      }
    }
  }

  /**
   * Get the current value, from dashboard if available and in tuning mode.
   *
   * @return The current value
   */
  public double get() {
    if (!hasDefault) {
      return 0.0;
    }
    if (!tuningMode) {
      return defaultValue;
    }
    if (dashboardNumber == null) {
      dashboardNumber = new LoggedNetworkNumber(key, defaultValue);
    }
    return dashboardNumber.get();
  }

  /**
   * Returns the dashboard key.
   *
   * @return the full key, including the /Tuning prefix
   */
  public String getKey() {
    return key;
  }

  /**
   * Checks whether the number has changed since our last check
   *
   * @param id Unique identifier for the caller to avoid conflicts when shared between multiple
   *     objects. Recommended approach is to pass the result of "hashCode()"
   * @return True if the number has changed since the last time this method was called, false
   *     otherwise.
   */
  public boolean hasChanged(int id) {
    double currentValue = get();
    Double lastValue = lastHasChangedValues.get(id);
    if (lastValue == null || currentValue != lastValue) {
      lastHasChangedValues.put(id, currentValue);
      return true;
    }
    return false;
  }

  /**
   * Runs action if any of the tunableNumbers have changed
   *
   * @param id Unique identifier for the caller to avoid conflicts when shared between multiple
   *     objects. Recommended approach is to pass the result of "hashCode()"
   * @param action Callback to run when any of the tunable numbers have changed. Access tunable
   *     numbers in order inputted in method
   * @param tunableNumbers All tunable numbers to check
   */
  public static void ifChanged(int id, Consumer<double[]> action, LoggedTunableNumber... tunableNumbers) {
    // Check every number (no short-circuit) so all of them record their current value; otherwise
    // numbers after the first changed one would report a change again next loop.
    boolean anyChanged = false;
    for (LoggedTunableNumber tunableNumber : tunableNumbers) {
      anyChanged |= tunableNumber.hasChanged(id);
    }
    if (anyChanged) {
      action.accept(Arrays.stream(tunableNumbers).mapToDouble(LoggedTunableNumber::get).toArray());
    }
  }

  /**
   * Runs action if any of the tunableNumbers have changed
   *
   * @param id Unique identifier for the caller (recommended: "hashCode()")
   * @param action Callback to run when any of the tunable numbers have changed
   * @param tunableNumbers All tunable numbers to check
   */
  public static void ifChanged(int id, Runnable action, LoggedTunableNumber... tunableNumbers) {
    ifChanged(id, values -> action.run(), tunableNumbers);
  }

  @Override
  public double getAsDouble() {
    return get();
  }
}
