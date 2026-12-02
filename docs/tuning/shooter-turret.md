# Shooter Turret Tuning Guide

## Scope
- `TurretManager` + `Turret` (left/right)
- Field-relative targeting, unwrapping, Talon Motion Magic Expo, launch lookahead

## Preflight
1. Put robot on blocks.
2. Command small positive turret motion and verify mechanism turns in the positive-angle direction used by software.
3. Verify left/right turret inversion constants independently.
4. Confirm turret gear ratio used for motor-mechanism conversion matches hardware.
5. Verify encoder zero alignment with the expected robot-relative zero axis.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Turret FF Characterization`

The routine performs a full forward sweep and reverse sweep across turret range.

## Recommended Order
1. Run turret FF characterization.
2. Tune closed-loop gains (`Turret/kP`, `kD`) for stable tracking.
3. Tune onboard Talon motion constraints (`Turret/MMCruiseVel`, `Turret/MMAccel`, `Turret/MMJerk`).
4. Tune lookahead (`Turret/PrelaunchLookaheadSec`) and TOF table.

## Visualization Logs
Use AdvantageScope:
- `Shooter/<Side>/Turret/CurrentTurretFieldPose`
- `Shooter/<Side>/Turret/LookaheadShotPose`
- `Shooter/<Side>/Turret/LookaheadIterationShotPoses`

## Validation Checks
- Field lock holds while rotating the robot.
- Wrap behavior is smooth when crossing ±pi.
- Lookahead shot pose converges across iterations.
