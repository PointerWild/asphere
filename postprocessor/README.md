# Postprocessor Boundary

`CUSTOMER_SIM_GCODE_V1` is implemented in the core generator/writer/parser. `PanasonicGM5PostProcessor` is deliberately fail-closed and always returns `BLOCKED` until verified physical axis topology, site configuration, native command semantics, and a validated site CN sample are supplied.

Do not rename the simulation `.cn` file to imply GM5 compatibility.
