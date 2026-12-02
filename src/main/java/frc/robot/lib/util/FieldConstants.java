package frc.robot.lib.util;

import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.Constants;
import java.io.IOException;
import java.nio.file.Path;

/** AprilTag field layout access. Replace the deploy layouts when changing game year or field. */
public final class FieldConstants {
    public static final double aprilTagWidthMeters = Units.inchesToMeters(6.5);
    public static final AprilTagLayoutType defaultAprilTagType = AprilTagLayoutType.OFFICIAL;
    public static final AprilTagFieldLayout kAprilTagLayoutFiltered =
            defaultAprilTagType.getLayout();
    public static final double fieldLength = kAprilTagLayoutFiltered.getFieldLength();
    public static final double fieldWidth = kAprilTagLayoutFiltered.getFieldWidth();
    public static final double kFieldLengthMeters = fieldLength;
    public static final double kFieldWidthMeters = fieldWidth;

    private FieldConstants() {}

    public enum FieldType {
        ANDYMARK("andymark"),
        WELDED("welded");

        private final String folder;

        FieldType(String folder) {
            this.folder = folder;
        }

        public String getJsonFolder() {
            return folder;
        }
    }

    public enum AprilTagLayoutType {
        OFFICIAL("2026-official"),
        NONE("2026-none");

        private final String name;
        private volatile AprilTagFieldLayout layout;
        private volatile String layoutString;

        AprilTagLayoutType(String name) {
            this.name = name;
        }

        public AprilTagFieldLayout getLayout() {
            if (layout == null) {
                synchronized (this) {
                    if (layout == null) {
                        try {
                            Path path =
                                    Constants.disableHAL
                                            ? Path.of(
                                                    "src",
                                                    "main",
                                                    "deploy",
                                                    "apriltags",
                                                    FieldType.WELDED.getJsonFolder(),
                                                    name + ".json")
                                            : Path.of(
                                                    Filesystem.getDeployDirectory().getPath(),
                                                    "apriltags",
                                                    FieldType.WELDED.getJsonFolder(),
                                                    name + ".json");
                            layout = new AprilTagFieldLayout(path);
                            layoutString = new ObjectMapper().writeValueAsString(layout);
                        } catch (IOException e) {
                            throw new RuntimeException("Unable to load AprilTag layout " + name, e);
                        }
                    }
                }
            }
            return layout;
        }

        public String getLayoutString() {
            if (layoutString == null) {
                getLayout();
            }
            return layoutString;
        }
    }
}
