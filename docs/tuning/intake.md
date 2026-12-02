# Intake Tuning Guide

## Scope
- `Intake` roller and arm

## Preflight
1. Put robot on blocks.
2. Command small positive roller output and verify the roller spins in the intake direction you define as positive.
3. Command small positive arm torque-current and verify arm moves in the positive-angle direction used by your arm setpoints.
4. Verify roller and arm motor inversion constants against observed motion.
5. Confirm roller and arm gear ratios in constants match the mechanical reductions on robot.
6. Verify arm angle zero and `ARM_GRAVITY_OFFSET_ROT` are defined so Phoenix cosine gravity uses mechanism angle correctly.

## Characterization Modes
Run from dashboard `Auto/Mode`:
- `Intake Roller FF Characterization`
- `Intake Arm FF Characterization`

Both routines use torque-current ramps and regress measured motor voltage vs measured velocity for `kS`/`kV`.
The arm routine now sweeps in both directions (deployed->stowed->deployed) for more complete data.

## Recommended Order
1. Run roller characterization, update roller FF constants if used in control.
2. Set arm gravity terms (`ARM_KG`, `ARM_GRAVITY_OFFSET_ROT`) so the arm can hold angle with minimal steady-state error.
3. Run bidirectional arm characterization.
4. Re-check arm position loop (`ARM_KP/KI/KD`) after FF and gravity updates.

## Validation Checks
- Roller accelerates smoothly and repeatably.
- Arm reaches stowed/deployed setpoints without overshoot.
- Current draw remains inside limits under sustained operation.
