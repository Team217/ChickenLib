package org.team217.chickenlib.hardware;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.ColorFlowAnimation;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.FireAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.controls.TwinkleAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.AnimationDirectionValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;

/**
 * Simple control of a CTRE CANdle LED controller: solid colors and the common animations, on any
 * range of LEDs. Generalized from the 2026 robot's Candle utility; robot-specific patterns (state
 * colors, mechanism indicators) belong in robot code, built from these methods:
 *
 * <pre>{@code
 * CandleLights leds = new CandleLights(31);
 * leds.configure(StripTypeValue.GRB, 1.0);
 * leds.colorFlow(8, 399, CandleLights.BLUE);   // enabled
 * leds.solid(0, 3, CandleLights.GREEN);         // indicator
 * }</pre>
 *
 * <p>LED ranges are inclusive (start..end). Animations use slot 0 unless a slot is given; a new
 * animation in the same slot replaces the old one. Requires CTRE Phoenix 6.
 */
public class CandleLights {
  /** Team 217 red (brightness 217). */
  public static final RGBWColor RED = new RGBWColor(217, 0, 0, 0);

  /** Team 217 green (brightness 217). */
  public static final RGBWColor GREEN = new RGBWColor(0, 217, 0, 0);

  /** Team 217 blue (brightness 217). */
  public static final RGBWColor BLUE = new RGBWColor(0, 0, 217, 0);

  /** Number of animation slots on the CANdle. */
  public static final int ANIMATION_SLOTS = 8;

  /** The CANdle being controlled. */
  private final CANdle candle;

  /**
   * Controls a CANdle on the default CAN bus.
   *
   * @param canId CAN ID of the CANdle
   */
  public CandleLights(int canId) {
    this.candle = new CANdle(canId);
  }

  /**
   * Wraps an existing CANdle (e.g. one on a CANivore bus).
   *
   * @param candle the CANdle to control
   */
  public CandleLights(CANdle candle) {
    this.candle = candle;
  }

  /**
   * Applies a basic configuration (with retries) and clears any old animations.
   *
   * @param stripType LED strip color order (most strips are GRB)
   * @param brightness 0..1
   * @return OK on success, otherwise the last configuration error
   */
  public StatusCode configure(StripTypeValue stripType, double brightness) {
    CANdleConfiguration config = new CANdleConfiguration();
    config.LED.StripType = stripType;
    config.LED.BrightnessScalar = brightness;
    config.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;
    StatusCode result = HardwareHelper.configCANdle(candle, config);
    clear();
    return result;
  }

  /** Clears all animation slots so nothing overlaps. */
  public void clear() {
    for (int i = 0; i < ANIMATION_SLOTS; i++) {
      candle.setControl(new EmptyAnimation(i));
    }
  }

  /**
   * Shows a solid color.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color color to show
   */
  public void solid(int start, int end, RGBWColor color) {
    candle.setControl(new SolidColor(start, end).withColor(color));
  }

  /**
   * Shows a strobing color (e.g. for errors) in slot 0.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color strobe color
   */
  public void strobe(int start, int end, RGBWColor color) {
    strobe(start, end, color, 0);
  }

  /**
   * Shows a strobing color.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color strobe color
   * @param slot animation slot (0 to {@link #ANIMATION_SLOTS} - 1)
   */
  public void strobe(int start, int end, RGBWColor color, int slot) {
    candle.setControl(new StrobeAnimation(start, end).withSlot(slot).withColor(color));
  }

  /**
   * Shows a fire animation (the 2026 robot's disabled pattern) in slot 0.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   */
  public void fire(int start, int end) {
    fire(start, end, 0);
  }

  /**
   * Shows a fire animation.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param slot animation slot (0 to {@link #ANIMATION_SLOTS} - 1)
   */
  public void fire(int start, int end, int slot) {
    candle.setControl(
        new FireAnimation(start, end)
            .withSlot(slot)
            .withDirection(AnimationDirectionValue.Backward)
            .withCooling(1)
            .withSparking(1)
            .withBrightness(1));
  }

  /**
   * Shows a color flowing along the strip (the 2026 robot's enabled pattern) in slot 0.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color flow color
   */
  public void colorFlow(int start, int end, RGBWColor color) {
    colorFlow(start, end, color, 0);
  }

  /**
   * Shows a color flowing along the strip.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color flow color
   * @param slot animation slot (0 to {@link #ANIMATION_SLOTS} - 1)
   */
  public void colorFlow(int start, int end, RGBWColor color, int slot) {
    candle.setControl(new ColorFlowAnimation(start, end).withSlot(slot).withColor(color));
  }

  /**
   * Shows a rainbow animation (the 2026 robot's auto pattern) in slot 0.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   */
  public void rainbow(int start, int end) {
    rainbow(start, end, 0);
  }

  /**
   * Shows a rainbow animation.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param slot animation slot (0 to {@link #ANIMATION_SLOTS} - 1)
   */
  public void rainbow(int start, int end, int slot) {
    candle.setControl(new RainbowAnimation(start, end).withSlot(slot));
  }

  /**
   * Shows a twinkle animation in slot 0.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color twinkle color
   */
  public void twinkle(int start, int end, RGBWColor color) {
    twinkle(start, end, color, 0);
  }

  /**
   * Shows a twinkle animation.
   *
   * @param start first LED index
   * @param end last LED index (inclusive)
   * @param color twinkle color
   * @param slot animation slot (0 to {@link #ANIMATION_SLOTS} - 1)
   */
  public void twinkle(int start, int end, RGBWColor color, int slot) {
    candle.setControl(new TwinkleAnimation(start, end).withSlot(slot).withColor(color));
  }

  /**
   * Returns the underlying CANdle, for anything not covered here.
   *
   * @return the CANdle
   */
  public CANdle getCANdle() {
    return candle;
  }
}
