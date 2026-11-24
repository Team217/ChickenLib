package org.team217.chickenlib.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Tests for the math module: TCMath, InterpolationTable and PoseUtil. */
class MathTest {

  /** map() converts values between ranges, including the endpoints. */
  @Test
  void mapConvertsBetweenRanges() {
    assertEquals(1500, TCMath.map(0, -1, 1, 500, 2500), 1e-9);
    assertEquals(500, TCMath.map(-1, -1, 1, 500, 2500), 1e-9);
    assertEquals(2500, TCMath.map(1, -1, 1, 500, 2500), 1e-9);
  }

  /** isWithinTolerance() excludes the edges and accepts negative tolerances. */
  @Test
  void toleranceIsStrict() {
    assertTrue(TCMath.isWithinTolerance(1.04, 1.0, 0.05));
    assertTrue(TCMath.isWithinTolerance(0.96, 1.0, -0.05)); // negative tolerance treated as positive
    assertFalse(TCMath.isWithinTolerance(1.05, 1.0, 0.05));
    assertFalse(TCMath.isWithinTolerance(2.0, 1.0, 0.05));
  }

  /** Regression test: points strictly inside a zone count as inside (the old code only saw edges). */
  @Test
  void boundingBox() {
    Rectangle2d zone = new Rectangle2d(new Translation2d(0, 0), new Translation2d(2, 1));
    assertTrue(TCMath.isInBoundingBox(new Translation2d(1, 0.5), zone), "strictly inside");
    assertTrue(TCMath.isInBoundingBox(new Translation2d(2, 0.5), zone), "on the edge");
    assertFalse(TCMath.isInBoundingBox(new Translation2d(3, 0.5), zone), "outside");
  }

  /** Yaw to a target is relative to the robot's heading; distance ignores heading. */
  @Test
  void yawAndDistanceToPose() {
    Pose2d robot = new Pose2d(0, 0, Rotation2d.fromDegrees(90)); // facing +y
    Pose2d target = new Pose2d(0, 2, Rotation2d.kZero); // straight ahead
    assertEquals(0.0, TCMath.getYawToPose(robot, target).getDegrees(), 1e-9);
    assertEquals(90.0, TCMath.getYawToPose(robot, new Pose2d(-1, 0, Rotation2d.kZero)).getDegrees(), 1e-9);
    assertEquals(2.0, TCMath.getDistanceToPose(robot, target), 1e-9);
  }

  /** Tables built from arrays interpolate, clamp at the ends, and reject mismatched lengths. */
  @Test
  void interpolationTableFromArrays() {
    InterpolationTable table = new InterpolationTable(new double[] {1, 2, 4}, new double[] {10, 20, 60});
    assertEquals(15, table.getValue(1.5), 1e-9);
    assertEquals(40, table.getValue(3), 1e-9);
    assertEquals(10, table.getValue(0), 1e-9); // clamps below range
    assertEquals(60, table.getValue(9), 1e-9); // clamps above range
    assertThrows(IllegalArgumentException.class, () -> new InterpolationTable(new double[] {1}, new double[] {1, 2}));
  }

  /**
   * Tables load from CSV files with a header, extra spaces, blank lines and chosen columns.
   *
   * @param dir temporary folder for the test CSV
   * @throws Exception if the file can't be written
   */
  @Test
  void interpolationTableFromCsv(@TempDir Path dir) throws Exception {
    Path csv = dir.resolve("shooter.csv");
    Files.writeString(csv, "distance,rpm,hood\n1.0, 3000, 10\n2.0,3500,20\n\n3.0,4500,30\n");
    InterpolationTable rpm = new InterpolationTable(csv.toFile());
    assertEquals(3250, rpm.getValue(1.5), 1e-9);
    assertEquals(4000, rpm.getValue(2.5), 1e-9);
    InterpolationTable hood = new InterpolationTable(new File(csv.toString()), 0, 2, true);
    assertEquals(25, hood.getValue(2.5), 1e-9);
  }

  /** rotateAbout() leaves the pivot point where it was. */
  @Test
  void rotateAboutKeepsPivotFixed() {
    Translation3d pivot = new Translation3d(0.2, 0.0, 0.5);
    Pose3d pose = PoseUtil.rotateAbout(pivot, new Rotation3d(0, Math.toRadians(30), 0));
    // The pivot point itself must not move when the component rotates
    Translation3d movedPivot = pivot.rotateBy(pose.getRotation()).plus(pose.getTranslation());
    assertEquals(0, movedPivot.getDistance(pivot), 1e-12);
  }

  /** compose() carries the inner component along with the outer one. */
  @Test
  void composeAppliesInnerThenOuter() {
    Pose3d turret = PoseUtil.rotateAbout(new Translation3d(), new Rotation3d(0, 0, Math.PI / 2));
    Pose3d hood = new Pose3d(new Translation3d(1, 0, 0), new Rotation3d());
    Pose3d combined = PoseUtil.compose(turret, hood);
    assertEquals(0.0, combined.getX(), 1e-12);
    assertEquals(1.0, combined.getY(), 1e-12); // hood offset rotated with the turret
  }
}
