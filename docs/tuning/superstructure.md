# Superstructure Tuning Guide

## Scope
- `Superstructure` goal transitions (`IDLE`, `DEPLOYED_IDLE`, `INTAKING`, `SHOOTING`, `CLIMBING`)

## Preflight
1. Complete motor inversion/direction and gear-ratio checks for intake, spindexer, and shooter first.
2. Verify each subsystem reaches stable standalone behavior before coordinated state testing.

## Characterization
No dedicated FF routine; this layer coordinates subsystem states.

## Recommended Order
1. Tune intake + spindexer individually first.
2. Validate transition timing between goals.
3. Verify `atGoal()` conditions for each state.
4. Stress-test transitions while driving and while shooting.

## Validation Checks
- No conflicting motor commands between states.
- Deterministic behavior on rapid operator goal changes.
- Clean recovery to `IDLE` when commands are interrupted.
