# Shooter Hood Tuning Guide

## Scope
- `Hood` (left/right)
- Position loop + distance map interpolation

## Preflight
1. Put robot on blocks.
2. Command small positive hood motion and verify angle increases in the software-positive direction.
3. Verify left/right hood inversion constants.
4. Confirm hood gear ratio in constants matches hardware reduction.
5. Verify hood min/max limits map to real mechanical endstops with margin.
6. Verify hood zero reference and `Hood/GravityArmPositionOffsetRot` so cosine gravity compensation is phased correctly.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Hood FF Characterization`

## Recommended Order
1. Set gravity terms (`Hood/kG`, `Hood/GravityArmPositionOffsetRot`) so hoods hold angle without bias.
2. Run hood FF characterization (bidirectional sweep).
3. Tune motion constraints (`Hood/MM*`) and PID (`Hood/kP`, `kD`).
4. Tune distance-to-angle map in `ShooterSetpoints.HOOD_ANGLE_MAP`.

## Validation Checks
- Hood reaches commanded angle with minimal overshoot.
- Symmetry between left and right hood response.
- Stable angle during repeated shot cycles.
