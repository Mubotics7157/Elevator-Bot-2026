# Shooter Flywheel Tuning Guide

## Scope
- `Flywheel` (left/right)
- Phase controller: startup, idle, ball, recovery

## Preflight
1. Clear gamepieces and run robot safely on blocks.
2. Command small positive flywheel output and verify rotation matches your positive-launch direction.
3. Verify left/right flywheel inversion constants.
4. Confirm flywheel gear ratio constant matches hardware.
5. Confirm torque-current limits are safe for wiring, breakers, and motor thermal limits.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Flywheel FF Characterization`

## Recommended Order
1. Run flywheel FF characterization.
2. Tune phase thresholds:
- `Flywheel/StartupReadyRPM`
- `Flywheel/RecoveryReadyRPM`
- `Flywheel/BallEntryDropRPM`
- `Flywheel/BallPhaseDurationSec`
3. Tune torque settings:
- `Flywheel/BallTorqueCurrentAmps`
- `Flywheel/TorqueCurrentPeakAmps`

## Validation Checks
- Rapid spin-up with no sustained overshoot.
- Repeatable speed after each launched gamepiece.
- Consistent behavior under low battery and high drivetrain load.
