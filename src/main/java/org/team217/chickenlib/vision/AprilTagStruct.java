package org.team217.chickenlib.vision;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.util.struct.Struct;
import java.nio.ByteBuffer;

/**
 * Struct serializer for WPILib's {@link AprilTag} (id + field pose), so tags can be published to
 * NetworkTables or logged with AdvantageKit, e.g.:
 *
 * <pre>{@code
 * Logger.recordOutput("Vision/Tags", AprilTagStruct.INSTANCE, tags.toArray(new AprilTag[0]));
 * }</pre>
 */
public class AprilTagStruct implements Struct<AprilTag> {
  /** Shared instance (the struct has no state). */
  public static final AprilTagStruct INSTANCE = new AprilTagStruct();

  @Override
  public Class<AprilTag> getTypeClass() {
    return AprilTag.class;
  }

  @Override
  public String getTypeName() {
    return "AprilTag";
  }

  @Override
  public int getSize() {
    return kSizeInt8 + Pose3d.struct.getSize();
  }

  @Override
  public String getSchema() {
    return "uint8 id;Pose3d pose";
  }

  @Override
  public Struct<?>[] getNested() {
    return new Struct<?>[] {Pose3d.struct};
  }

  @Override
  public AprilTag unpack(ByteBuffer bb) {
    int id = Byte.toUnsignedInt(bb.get());
    Pose3d pose = Pose3d.struct.unpack(bb);
    return new AprilTag(id, pose);
  }

  @Override
  public void pack(ByteBuffer bb, AprilTag value) {
    bb.put((byte) value.ID);
    Pose3d.struct.pack(bb, value.pose);
  }
}
