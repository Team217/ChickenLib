package org.team217.chickenlib.math;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/** ThunderChickens math helpers. */
public final class TCMath {
  /** Static utility class; not instantiable. */
  private TCMath() {}

  /**
   * Map a value from one range of numbers to another
   *
   * <p>Example: Value in -1 to 1 range and want to map to 500 to 2500 for a Servo's pulse width
   *
   * @param value Value to map that is in the old range
   * @param oldMin Old range minimum value
   * @param oldMax Old range maximum value
   * @param newMin New range minimum value
   * @param newMax New range maximum value
   * @return new value that is mapped to new range
   */
  public static double map(double value, double oldMin, double oldMax, double newMin, double newMax) {
    return ((value - oldMin) / (oldMax - oldMin)) * (newMax - newMin) + newMin;
  }

  /**
   * Checks if a value is within tolerance in reference to a target
   *
   * @param value Current value to check
   * @param target Desired target value to check
   * @param tolerance Value to create a range around target for valid values to be within tolerance
   * @return True if value is strictly within +/- the tolerance of the target, false if not
   */
  public static boolean isWithinTolerance(double value, double target, double tolerance) {
    return ((target + Math.abs(tolerance)) > value && (target - Math.abs(tolerance)) < value);
  }

  /**
   * Checks if a Robot is within an area
   *
   * @param robotPosition Robot position
   * @param boundingBox Rectangle that represents a zone on the field
   * @return True if the position is inside the rectangle or on its edge, false if outside of it
   */
  public static boolean isInBoundingBox(Translation2d robotPosition, Rectangle2d boundingBox) {
    // contains() = inside or on the edge. (intersects() only checks the perimeter, which the 2026
    // robot-code version used by mistake, so points strictly inside returned false.)
    return boundingBox.contains(robotPosition);
  }

  /**
   * Returns the yaw from your robot to a target, relative to the robot's heading.
   *
   * @param robotPose Current pose of the robot
   * @param targetPose Pose of the target on the field
   * @return Yaw to the target (0 = straight ahead, positive = to the left)
   */
  public static Rotation2d getYawToPose(Pose2d robotPose, Pose2d targetPose) {
    Translation2d relativeTrl = targetPose.relativeTo(robotPose).getTranslation();
    return new Rotation2d(relativeTrl.getX(), relativeTrl.getY());
  }

  /**
   * Returns the distance between two poses
   *
   * @param robotPose Pose of the robot
   * @param targetPose Pose of the target
   * @return distance to the pose
   */
  public static double getDistanceToPose(Pose2d robotPose, Pose2d targetPose) {
    return robotPose.getTranslation().getDistance(targetPose.getTranslation());
  }
}
