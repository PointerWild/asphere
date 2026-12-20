# CUSTOMER_SIM_GCODE_R02 — private, offline-only numbered dialect

This version adds a signed conditional ASP pass and strict block numbering to the historical V1 semantics. It is not a native GM5 adapter. The file assumes an already initialized virtual start state at the left endpoint; no physical initial state is established.

- N10 G90; N15 G56 X... Z... (assign current virtual X/Z datum; no motion or time advance); N20 G21; N30 G93.
- The initial unit context is the explicit virtual mm assumption, restated by G21. The private decoder validates the prescribed precondition; no physical decoder state is claimed.
- N40–N140 are numbered safety/contract metadata. N150 G0 records the same initial virtual X/Z and the initial B/C state, with no travel or time advance. N160 M3 S... activates the inherited virtual tool spindle. First G1 N170, subsequent N += 10. Every line, including comment metadata and M5/M30, has a number. The 2,000,001 node cap bounds N far below the manual's 4294967295 maximum.
- G56 has X/Z only. A/B/C in native G56 are coordinate rotation convention-dependent fields, not demonstrated physical rotary axis commands. No arbitrary G56 B0 or C0 is copied.
- X: signed meridian; Z: sag; B: +Z normal's meridian angle (deg); C: unwrapped virtual workpiece phase (deg). Geometry is conditional, tool compensation NOT_APPLIED.
- Every G1 requires all four coordinates to 9 fractional digits and a finite positive F. F = 60/dt in inverse minutes, as in V1, **not** GM5's documented u/s meaning. M3/M5/M30 retain only private simulation semantics.
- Independent C++ tokenizer validates ordering, exact numbered metadata, datum equality, axes, single center, positive durations and endpoints. The legacy motion reconstruction engine is reused, not the writer. Independent Python also parses the actual file and computes Decimal geometry and time law without importing C++.
- No E fields copied from LT_TEST_XBZ. No physical native-control compatibility or actual axis/spindle/jerk/collision acceptance.
