package org.team217.chickenlib.field;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/** Tests for alliance flipping on rotational and mirrored fields. */
class AllianceFlipUtilTest {
  /** Test field length (m). */
  private static final double LENGTH = 16.54;
  /** Test field width (m). */
  private static final double WIDTH = 8.07;

  /** Restores the default configuration so tests don't affect each other. */
  @AfterEach
  void restore() {
    AllianceFlipUtil.configure(LENGTH, WIDTH, AllianceFlipUtil.Symmetry.ROTATIONAL);
  }

  /** Rotational fields flip x and y and turn the heading 180°. */
  @Test
  void rotationalFlipsBothAxesAndTurnsAround() {
    AllianceFlipUtil.configure(LENGTH, WIDTH, AllianceFlipUtil.Symmetry.ROTATIONAL);
    Pose2d flipped = AllianceFlipUtil.flip(new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(30)));
    assertEquals(LENGTH - 2.0, flipped.getX(), 1e-12);
    assertEquals(WIDTH - 1.0, flipped.getY(), 1e-12);
    assertEquals(-150.0, flipped.getRotation().getDegrees(), 1e-9);
  }

  /** Mirrored fields flip only x and mirror the heading (θ to 180° − θ). */
  @Test
  void mirroredFlipsOnlyXAndMirrorsHeading() {
    AllianceFlipUtil.configure(LENGTH, WIDTH, AllianceFlipUtil.Symmetry.MIRRORED);
    Pose2d flipped = AllianceFlipUtil.flip(new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(30)));
    assertEquals(LENGTH - 2.0, flipped.getX(), 1e-12);
    assertEquals(1.0, flipped.getY(), 1e-12);
    assertEquals(150.0, flipped.getRotation().getDegrees(), 1e-9);
  }

  /** Flipping a 3D pose twice gives back the original, for both symmetries. */
  @Test
  void flippingTwiceReturnsOriginal() {
    for (AllianceFlipUtil.Symmetry s : AllianceFlipUtil.Symmetry.values()) {
      AllianceFlipUtil.configure(LENGTH, WIDTH, s);
      Pose3d p = new Pose3d(new Translation3d(3, 2, 0.5), new Rotation3d(0.1, -0.2, 0.7));
      Pose3d back = AllianceFlipUtil.flip(AllianceFlipUtil.flip(p));
      assertEquals(0, back.getTranslation().getDistance(p.getTranslation()), 1e-12, s.name());
      // Compare rotation matrices: a quaternion and its negative are the same rotation
      var diff = back.getRotation().toMatrix().minus(p.getRotation().toMatrix());
      assertEquals(0, diff.normF(), 1e-9, s.name());
    }
  }

  /** The 3D rotation flip agrees with the 2D heading flip for pure yaw rotations. */
  @Test
  void threeDimensionalFlipMatchesTwoDimensionalForYaw() {
    for (AllianceFlipUtil.Symmetry s : AllianceFlipUtil.Symmetry.values()) {
      AllianceFlipUtil.configure(LENGTH, WIDTH, s);
      for (double deg : new double[] {0, 30, 90, 135, -60}) {
        double yaw2d = AllianceFlipUtil.flip(Rotation2d.fromDegrees(deg)).getRadians();
        double yaw3d = AllianceFlipUtil.flip(new Rotation3d(0, 0, Math.toRadians(deg))).getZ();
        assertEquals(0, Rotation2d.fromRadians(yaw2d).minus(Rotation2d.fromRadians(yaw3d)).getRadians(), 1e-9,
            s + " at " + deg + " deg");
      }
    }
  }

  /** Height (z) is never flipped. */
  @Test
  void zIsUnchanged() {
    Translation3d t = AllianceFlipUtil.flip(new Translation3d(1, 2, 1.5));
    assertEquals(1.5, t.getZ(), 1e-12);
  }
}
