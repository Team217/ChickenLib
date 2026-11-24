package org.team217.chickenlib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Method;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;
import org.team217.chickenlib.logging.LoggedTunableNumber;

/** Tests for small pieces of the controller and logging modules that run without robot hardware. */
class UtilityModulesTest {

  /**
   * PS4 trigger axes (-1..1) are rescaled to 0..1 like Xbox triggers.
   *
   * @throws Exception if the method can't be accessed by reflection
   */
  @Test
  void ps4TriggersAreRescaledToZeroToOne() throws Exception {
    Method m = Class.forName("org.team217.chickenlib.controller.PS4Controller")
        .getDeclaredMethod("triggerToUnit", double.class);
    m.setAccessible(true);
    assertEquals(0.0, (double) m.invoke(null, -1.0), 1e-12); // released
    assertEquals(0.5, (double) m.invoke(null, 0.0), 1e-12);
    assertEquals(1.0, (double) m.invoke(null, 1.0), 1e-12); // fully pressed
  }

  /** With tuning mode off, tunable numbers return their defaults. */
  @Test
  void tunableNumberUsesDefaultWhenNotTuning() {
    LoggedTunableNumber.setTuningMode(false);
    LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 0.5);
    assertEquals(0.5, kP.get(), 1e-12);
    assertEquals(0.5, kP.getAsDouble(), 1e-12);
    assertEquals("/Tuning/Test/kP", kP.getKey());
    assertEquals(0.0, new LoggedTunableNumber("Test/noDefault").get(), 1e-12);
  }

  /** Regression test: change detection is per caller, and ifChanged runs its action only once. */
  @Test
  void tunableNumberChangeDetection() {
    LoggedTunableNumber.setTuningMode(false);
    LoggedTunableNumber a = new LoggedTunableNumber("Test/a", 1.0);
    LoggedTunableNumber b = new LoggedTunableNumber("Test/b", 2.0);
    assertTrue(a.hasChanged(1), "first check always reports a change");
    assertFalse(a.hasChanged(1));
    assertTrue(a.hasChanged(2), "each caller id is tracked separately");

    AtomicInteger calls = new AtomicInteger();
    double[][] seen = new double[1][];
    LoggedTunableNumber.ifChanged(7, values -> { calls.incrementAndGet(); seen[0] = values; }, a, b);
    LoggedTunableNumber.ifChanged(7, values -> calls.incrementAndGet(), a, b);
    assertEquals(1, calls.get(), "action runs only when something changed");
    assertEquals(1.0, seen[0][0], 1e-12);
    assertEquals(2.0, seen[0][1], 1e-12);
  }
}
