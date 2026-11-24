package org.team217.chickenlib.math;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

/**
 * 3D pose helpers, mainly for articulated robot models in AdvantageScope (component poses for
 * turrets, hoods, intakes, arms).
 */
public final class PoseUtil {
  /** Static utility class; not instantiable. */
  private PoseUtil() {}

  /**
   * Pose that rotates a component about a pivot point. Use it for a robot-model component whose CAD
   * origin is the robot origin: the result is the pose to log for that component.
   *
   * @param pivot pivot location in the robot frame
   * @param rotation rotation of the component from its CAD pose
   * @return the component's pose (the pivot point stays where it is)
   */
  public static Pose3d rotateAbout(Translation3d pivot, Rotation3d rotation) {
    return new Pose3d(pivot.minus(pivot.rotateBy(rotation)), rotation);
  }

  /**
   * Applies {@code inner} first, then {@code outer}, for a component carried by another (e.g. a
   * hood riding on a turret).
   *
   * @param outer pose of the carrying component (e.g. the turret)
   * @param inner pose of the carried component relative to its CAD pose (e.g. the hood)
   * @return the carried component's combined pose
   */
  public static Pose3d compose(Pose3d outer, Pose3d inner) {
    return outer.transformBy(new Transform3d(inner.getTranslation(), inner.getRotation()));
  }
}
