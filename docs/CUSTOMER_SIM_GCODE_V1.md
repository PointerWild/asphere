# CUSTOMER_SIM_GCODE_V1 — Offline Dialect Specification

This is a project-defined offline simulation dialect. The `.cn` extension is a requested artifact name only. The dialect is **not DIN 66025 certification** and is **not Panasonic AGM5CHE032T native syntax**.

## Modal commands

- `G21`: virtual linear coordinate unit is millimetre under an explicit simulation-only assumption.
- `G90`: absolute coordinates.
- `G93`: inverse-time block duration mode.
- `G0`: initial virtual position only.
- `G1`: one coordinated virtual X/Z/B/C segment.
- `M3 S...`: start the simulated tool spindle at S rpm.
- `M5`: stop simulated tool spindle.
- `M30`: end of program.

## Axis meanings

- X: virtual radial coordinate, mm assumption.
- Z: virtual asphere sag coordinate, mm assumption.
- B: virtual meridional normal angle, degrees.
- C: unwrapped virtual workpiece rotary coordinate, degrees.

C is not wrapped at 360 degrees. Workpiece spindle speed is reconstructed from C motion. Tool spindle speed is independently represented by the simulation-dialect `M3 S` state.

## G93 semantics

For each G1 block, F is mandatory and means inverse minutes. If a block duration is \(\Delta t\) seconds:

\[
F=\frac{60}{\Delta t}\quad [1/\mathrm{min}],\qquad \Delta t=\frac{60}{F}\quad [s].
\]

The block is a linear interpolation in the four virtual coordinates. Every G1 line must specify X, Z, B, C and F.

## Safety metadata

Every file must include:

- `STATUS: SIMULATION_ONLY`
- `AXIS_MAP: VIRTUAL_ONLY`
- `TOOL_COMPENSATION: NOT_APPLIED`
- `GM5_NATIVE: NOT_VERIFIED`
- `PRODUCTION_APPROVED = FALSE`
- `ALLOW_MACHINE_EXPORT = FALSE`

The parser rejects missing metadata, unsupported commands, missing axes, missing F, and `OFFLINE_TEST_BEGIN` / `OFFLINE_TEST_END` markers.

## Non-claims

No statement is made about GM5 support for G93, B/C interpolation, physical C spindle control, or mixed linear/rotary feed semantics. Do not load this file into a real machine.
