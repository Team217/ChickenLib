// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Modified for ChickenLib (Team 217): field size and symmetry are configurable instead of coming
// from robot constants, and unconditional flip() methods were added.

package org.team217.chickenlib.field;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Converts field positions defined from the blue alliance's side to the red alliance's side.
 *
 * <p>Define every field location once, from the blue side, and wrap it in {@code apply(...)}: on
 * the red alliance it's flipped, on blue it's returned unchanged. {@code flip(...)} always flips.
 *
 * <p>Configure once per season (before use) if the defaults don't fit:
 *
 * <pre>{@code
 * AllianceFlipUtil.configure(FieldConstants.fieldLength, FieldConstants.fieldWidth,
 *     AllianceFlipUtil.Symmetry.ROTATIONAL);
 * }</pre>
 *
 * Defaults: field size from WPILib's default AprilTag layout for the season, {@link
 * Symmetry#ROTATIONAL} symmetry (as in 2026).
 */
public final class AllianceFlipUtil {
  /** Static utility class; not instantiable. */
  private AllianceFlipUtil() {}

  /** How the red side of the field relates to the blue side. */
  public enum Symmetry {
    /** Red is blue rotated 180° about the field center: x and y both flip (2026 and others). */
    ROTATIONAL,
    /** Red is blue mirrored across the center line: only x flips (e.g. 2024). */
    MIRRORED
  }

  /** Field length in meters (NaN until configured or loaded). */
  private static double fieldLength = Double.NaN;
  /** Field width in meters (NaN until configured or loaded). */
  private static double fieldWidth = Double.NaN;
  /** Field symmetry. */
  private static Symmetry symmetry = Symmetry.ROTATIONAL;

  /**
   * Sets the field size and symmetry.
   *
   * @param fieldLengthMeters field length (x direction) in meters
   * @param fieldWidthMeters field width (y direction) in meters
   * @param fieldSymmetry how the red side relates to the blue side
   */
  public static void configure(double fieldLengthMeters, double fieldWidthMeters, Symmetry fieldSymmetry) {
    fieldLength = fieldLengthMeters;
    fieldWidth = fieldWidthMeters;
    symmetry = fieldSymmetry;
  }

  /**
   * Sets the field size from an AprilTag layout, and the symmetry.
   *
   * @param layout layout whose field size to use
   * @param fieldSymmetry how the red side relates to the blue side
   */
  public static void configure(AprilTagFieldLayout layout, Symmetry fieldSymmetry) {
    configure(layout.getFieldLength(), layout.getFieldWidth(), fieldSymmetry);
  }

  /**
   * Returns the field length used for flipping.
   *
   * @return field length in meters
   */
  public static double getFieldLength() {
    ensureConfigured();
    return fieldLength;
  }

  /**
   * Returns the field width used for flipping.
   *
   * @return field width in meters
   */
  public static double getFieldWidth() {
    ensureConfigured();
    return fieldWidth;
  }

  /**
   * Returns the field symmetry used for flipping.
   *
   * @return the symmetry
   */
  public static Symmetry getSymmetry() {
    return symmetry;
  }

  /** Loads the field size from the season's default AprilTag layout if it wasn't configured. */
  private static void ensureConfigured() {
    if (Double.isNaN(fieldLength) || Double.isNaN(fieldWidth)) {
      AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
      fieldLength = layout.getFieldLength();
      fieldWidth = layout.getFieldWidth();
    }
  }

  /**
   * Checks whether we should actually flip coordinates
   *
   * @return true when the Driver Station reports the red alliance
   */
  public static boolean shouldFlip() {
    return DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == DriverStation.Alliance.Red;
  }

  // ---------------------------------------------------------------- conditional (alliance-aware)

  /**
   * Flips an X-coordinate if we're on red.
   *
   * @param x blue-side X-coordinate in meters
   * @return the flipped X on red, otherwise x unchanged
   */
  public static double applyX(double x) {
    return shouldFlip() ? flipX(x) : x;
  }

  /**
   * Flips a Y-coordinate if we're on red.
   *
   * @param y blue-side Y-coordinate in meters
   * @return the flipped Y on red, otherwise y unchanged
   */
  public static double applyY(double y) {
    return shouldFlip() ? flipY(y) : y;
  }

  /**
   * Flips a translation if we're on red.
   *
   * @param translation blue-side position
   * @return the flipped position on red, otherwise unchanged
   */
  public static Translation2d apply(Translation2d translation) {
    return shouldFlip() ? flip(translation) : translation;
  }

  /**
   * Flips a rotation if we're on red.
   *
   * @param rotation blue-side heading
   * @return the flipped heading on red, otherwise unchanged
   */
  public static Rotation2d apply(Rotation2d rotation) {
    return shouldFlip() ? flip(rotation) : rotation;
  }

  /**
   * Flips a pose (position and rotation) if we're on red.
   *
   * @param pose blue-side pose
   * @return the flipped pose on red, otherwise unchanged
   */
  public static Pose2d apply(Pose2d pose) {
    return shouldFlip() ? flip(pose) : pose;
  }

  /**
   * Flips a 3D translation (z unchanged) if we're on red.
   *
   * @param translation blue-side position
   * @return the flipped position on red, otherwise unchanged
   */
  public static Translation3d apply(Translation3d translation) {
    return shouldFlip() ? flip(translation) : translation;
  }

  /**
   * Flips a 3D rotation if we're on red.
   *
   * @param rotation blue-side rotation
   * @return the flipped rotation on red, otherwise unchanged
   */
  public static Rotation3d apply(Rotation3d rotation) {
    return shouldFlip() ? flip(rotation) : rotation;
  }

  /**
   * Flips a 3D pose if we're on red.
   *
   * @param pose blue-side pose
   * @return the flipped pose on red, otherwise unchanged
   */
  public static Pose3d apply(Pose3d pose) {
    return shouldFlip() ? flip(pose) : pose;
  }

  // ---------------------------------------------------------------- unconditional

  /**
   * Flips an X-coordinate to the other alliance's side.
   *
   * @param x X-coordinate in meters
   * @return fieldLength - x
   */
  public static double flipX(double x) {
    return getFieldLength() - x;
  }

  /**
   * Flips a Y-coordinate to the other alliance's side (unchanged for {@link Symmetry#MIRRORED}
   * fields).
   *
   * @param y Y-coordinate in meters
   * @return fieldWidth - y on rotational fields, y on mirrored fields
   */
  public static double flipY(double y) {
    return symmetry == Symmetry.ROTATIONAL ? getFieldWidth() - y : y;
  }

  /**
   * Flips a translation to the other alliance's side.
   *
   * @param translation position
   * @return the flipped position
   */
  public static Translation2d flip(Translation2d translation) {
    return new Translation2d(flipX(translation.getX()), flipY(translation.getY()));
  }

  /**
   * Flips a heading. Rotational fields: heading + 180°. Mirrored fields: heading θ becomes 180° − θ.
   *
   * @param rotation heading
   * @return the flipped heading
   */
  public static Rotation2d flip(Rotation2d rotation) {
    return symmetry == Symmetry.ROTATIONAL
        ? rotation.rotateBy(Rotation2d.kPi)
        : new Rotation2d(-rotation.getCos(), rotation.getSin());
  }

  /**
   * Flips a pose to the other alliance's side.
   *
   * @param pose pose
   * @return the flipped pose
   */
  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }

  /**
   * Flips a 3D translation to the other alliance's side (z unchanged).
   *
   * @param translation position
   * @return the flipped position
   */
  public static Translation3d flip(Translation3d translation) {
    return new Translation3d(flipX(translation.getX()), flipY(translation.getY()), translation.getZ());
  }

  /**
   * Flips a 3D rotation. Rotational fields: rotate 180° about the vertical axis. Mirrored fields:
   * reflect across the center line, which takes a heading θ to 180° − θ (same as the 2D version).
   *
   * @param rotation rotation
   * @return the flipped rotation
   */
  public static Rotation3d flip(Rotation3d rotation) {
    if (symmetry == Symmetry.ROTATIONAL) {
      return rotation.rotateBy(new Rotation3d(0.0, 0.0, Math.PI));
    }
    // Reflect x: (M R M) with M = diag(-1, 1, 1), then turn 180° so the robot keeps facing "forward"
    var m = rotation.toMatrix();
    var reflected = m.copy();
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        if ((i == 0) != (j == 0)) {
          reflected.set(i, j, -m.get(i, j));
        }
      }
    }
    return new Rotation3d(reflected).rotateBy(new Rotation3d(0.0, 0.0, Math.PI));
  }

  /**
   * Flips a 3D pose to the other alliance's side.
   *
   * @param pose pose
   * @return the flipped pose
   */
  public static Pose3d flip(Pose3d pose) {
    return new Pose3d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }
}
