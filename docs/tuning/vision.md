# Vision Tuning Guide

## Configure camera transforms

1. Set each camera's NetworkTables name in `VisionConstants`.
2. Measure the camera position relative to the robot center, in meters.
3. Set camera yaw, pitch, and roll to match its installed orientation.
4. Confirm the real and PhotonVision simulation implementations use the same transforms.

## Check pose estimates

1. Place the robot at a known field pose with several AprilTags visible.
2. Compare each camera's reported pose and timestamp with drivetrain odometry.
3. Check single-tag and multi-tag estimates at different distances and viewing angles.
4. Tune ambiguity, tag-area, and standard-deviation thresholds only after the transforms are correct.
5. Review `Vision` and `RobotState` AdvantageKit logs to confirm accepted measurements are fused.

Use the AprilTag layout for the field being played. Incorrect layouts or camera transforms can make an otherwise valid estimate appear inaccurate.
