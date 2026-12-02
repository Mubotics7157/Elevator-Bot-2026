# Vision Tuning Guide

## Scope
- `VisionSubsystem` + robot-state pose fusion

## Preflight
1. Complete drive and turret direction/inversion validation first.
2. Verify camera mounting orientation (pitch/yaw/roll signs) against the software transforms.
3. Verify camera-to-robot translation measurements and unit consistency.

## Characterization
No direct feedforward characterization routine applies.

## Recommended Order
1. Verify camera extrinsics and mounting measurements.
2. Validate tag detection consistency across field zones.
3. Tune fusion acceptance thresholds to reject outliers.
4. Validate autonomous start pose convergence before movement.

## Validation Checks
- Pose estimate is stable when robot is stationary.
- No large jumps when crossing tag visibility boundaries.
- Fused pose tracks odometry without long-term drift spikes.
