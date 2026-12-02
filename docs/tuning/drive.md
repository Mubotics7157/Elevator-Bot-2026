# Drive Tuning Guide

## Scope
- `DriveSubsystem`
- Swerve wheel radius + drivetrain feedforward + SysId gains

## Preflight
1. Put robot on blocks.
2. Command small positive wheel velocity and verify wheel spin direction matches your expected +X drive direction.
3. Verify steering motor inversion by commanding a known module angle step and checking sign of rotation.
4. Confirm drive and steer gear ratios in constants match actual hardware reductions.
5. Confirm encoder units and conversion math produce physically plausible wheel speed values.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Drive Wheel Radius Characterization`
- `Drive Simple FF Characterization`
- `Drive SysId (Quasistatic Forward)`
- `Drive SysId (Quasistatic Reverse)`
- `Drive SysId (Dynamic Forward)`
- `Drive SysId (Dynamic Reverse)`

## Recommended Order
1. Wheel radius characterization.
2. Simple FF characterization (`kS`, `kV`).
3. SysId quasistatic + dynamic to refine closed-loop model.
4. Validate path tracking on short and long paths.

## Validation Checks
- Wheel radius results are repeatable within a small band.
- Heading hold is stable during translation.
- No oscillation in velocity or steering at low speeds.
