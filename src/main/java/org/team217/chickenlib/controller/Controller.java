package org.team217.chickenlib.controller;

import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * Controller-agnostic gamepad interface, so robot code can bind buttons once and work with either
 * an Xbox or a PS4 controller.
 *
 * <p>Face buttons are named by position: up = Y / Triangle, down = A / Cross, left = X / Square,
 * right = B / Circle. Methods returning {@link Trigger} are for command bindings; methods ending in
 * {@code Bool} read the button's current state directly.
 *
 * <p>Authors: Dominic Davis and Adam Kausch (Team 217). Revision history: DD 11/16/2023 initial
 * creation; AJK 01/26/2024 rumble; moved to ChickenLib 2026 (configurable trigger deadband).
 */
public interface Controller {
  // ---------------------------------------------------------------- axes

  /**
   * Left stick X axis.
   *
   * @return -1 (left) to 1 (right)
   */
  double getLeftX();

  /**
   * Left stick Y axis.
   *
   * @return -1 (up) to 1 (down); negate it for "forward"
   */
  double getLeftY();

  /**
   * Right stick X axis.
   *
   * @return -1 (left) to 1 (right)
   */
  double getRightX();

  /**
   * Right stick Y axis.
   *
   * @return -1 (up) to 1 (down)
   */
  double getRightY();

  /**
   * Left trigger, the same range on every controller type.
   *
   * @return 0 (released) to 1 (fully pressed)
   */
  double getLeftTriggerAxis();

  /**
   * Right trigger, the same range on every controller type.
   *
   * @return 0 (released) to 1 (fully pressed)
   */
  double getRightTriggerAxis();

  // ---------------------------------------------------------------- right side

  /**
   * Right stick press.
   *
   * @return a trigger active while the right stick is pressed in
   */
  Trigger rightStick();

  /**
   * Right bumper (RB / R1).
   *
   * @return a trigger active while the right bumper is held
   */
  Trigger rightBumper();

  /**
   * Right bumper state right now.
   *
   * @return true while the right bumper is held
   */
  boolean rightBumperBool();

  /**
   * Whether the right trigger is pressed past the deadband.
   *
   * @return true while the right trigger is pressed past the deadband
   */
  boolean rightTriggerPressed();

  /**
   * Right trigger pressed past the deadband (a light press).
   *
   * @return a trigger active while the right trigger is past the deadband
   */
  Trigger rightTriggerMin();

  /**
   * Right trigger pressed most of the way (the controller's digital trigger).
   *
   * @return a trigger active while the right trigger is pressed most of the way
   */
  Trigger rightTriggerMax();

  // ---------------------------------------------------------------- left side

  /**
   * Left stick press.
   *
   * @return a trigger active while the left stick is pressed in
   */
  Trigger leftStick();

  /**
   * Left bumper (LB / L1).
   *
   * @return a trigger active while the left bumper is held
   */
  Trigger leftBumper();

  /**
   * Left bumper state right now.
   *
   * @return true while the left bumper is held
   */
  boolean leftBumperBool();

  /**
   * Whether the left trigger is pressed past the deadband.
   *
   * @return true while the left trigger is pressed past the deadband
   */
  boolean leftTriggerPressed();

  /**
   * Left trigger pressed most of the way (the controller's digital trigger).
   *
   * @return a trigger active while the left trigger is pressed most of the way
   */
  Trigger leftTriggerMax();

  /**
   * Left trigger pressed past the deadband (a light press).
   *
   * @return a trigger active while the left trigger is past the deadband
   */
  Trigger leftTriggerMin();

  // ---------------------------------------------------------------- face buttons

  /**
   * Top face button (Y / Triangle).
   *
   * @return a trigger active while the button is held
   */
  Trigger upButton();

  /**
   * Top face button state right now.
   *
   * @return true while Y / Triangle is held
   */
  boolean upButtonBool();

  /**
   * Bottom face button (A / Cross).
   *
   * @return a trigger active while the button is held
   */
  Trigger downButton();

  /**
   * Bottom face button state right now.
   *
   * @return true while A / Cross is held
   */
  boolean downButtonBool();

  /**
   * Left face button (X / Square).
   *
   * @return a trigger active while the button is held
   */
  Trigger leftButton();

  /**
   * Left face button state right now.
   *
   * @return true while X / Square is held
   */
  boolean leftButtonBool();

  /**
   * Right face button (B / Circle).
   *
   * @return a trigger active while the button is held
   */
  Trigger rightButton();

  /**
   * Right face button state right now.
   *
   * @return true while B / Circle is held
   */
  boolean rightButtonBool();

  // ---------------------------------------------------------------- misc buttons

  /**
   * PS logo button (never active on Xbox).
   *
   * @return a trigger active while the button is held
   */
  Trigger logoButton();

  /**
   * Share (PS4) / View or Back (Xbox) button.
   *
   * @return a trigger active while the button is held
   */
  Trigger shareViewButton();

  /**
   * Options (PS4) / Menu or Start (Xbox) button.
   *
   * @return a trigger active while the button is held
   */
  Trigger optionsMenuButton();

  /**
   * Touchpad press (PS4 only; never active on Xbox).
   *
   * @return a trigger active while the touchpad is pressed
   */
  Trigger touchpadShareButton();

  // ---------------------------------------------------------------- D-pad (POV)

  /**
   * D-pad not pressed.
   *
   * @return a trigger active while no D-pad direction is pressed
   */
  Trigger povCenter();

  /**
   * D-pad down.
   *
   * @return a trigger active while D-pad down is pressed
   */
  Trigger povDown();

  /**
   * D-pad down-left.
   *
   * @return a trigger active while D-pad down-left is pressed
   */
  Trigger povDownLeft();

  /**
   * D-pad down-right.
   *
   * @return a trigger active while D-pad down-right is pressed
   */
  Trigger povDownRight();

  /**
   * D-pad left.
   *
   * @return a trigger active while D-pad left is pressed
   */
  Trigger povLeft();

  /**
   * D-pad right.
   *
   * @return a trigger active while D-pad right is pressed
   */
  Trigger povRight();

  /**
   * D-pad up.
   *
   * @return a trigger active while D-pad up is pressed
   */
  Trigger povUp();

  /**
   * D-pad up-left.
   *
   * @return a trigger active while D-pad up-left is pressed
   */
  Trigger povUpLeft();

  /**
   * D-pad up-right.
   *
   * @return a trigger active while D-pad up-right is pressed
   */
  Trigger povUpRight();

  // ---------------------------------------------------------------- rumble

  /**
   * Sets the controller's rumble.
   *
   * @param rumbleType which motor(s) to rumble
   * @param output strength, 0 (off) to 1 (full)
   */
  void setRumble(RumbleType rumbleType, double output);
}
