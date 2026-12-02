# Spindexer Tuning Guide

## Scope
- `Spindexer` wheel + dual feeders

## Preflight
1. Put robot on blocks and clear gamepieces.
2. Command small positive spindexer output and verify it rotates in your defined positive feed direction.
3. Command small positive feeder output and verify both feeders spin in the same effective feed direction.
4. Verify spindexer and feeder inversion constants against observed behavior.
5. Confirm spindexer and feeder gear ratios in constants match physical drivetrain ratios.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Spindexer FF Characterization`
- `Feeder FF Characterization`

Both routines use torque-current ramps and regress measured voltage vs measured velocity.

## Recommended Order
1. Characterize spindexer wheel first.
2. Characterize feeders second.
3. Validate synchronized throughput with loaded gamepieces.

## Validation Checks
- Left/right feeder speeds stay closely matched.
- No stalling at nominal shooting feed setpoints.
- Voltage/current remain stable when drivetrain is under load.
