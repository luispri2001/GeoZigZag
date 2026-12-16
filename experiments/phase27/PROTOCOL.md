# GZZ-P27 pose isolation
Freeze nominal scene and four Phase 2.6 tracks, with a 1 s oblique view at +25°
before each profile. Paired RGB-D and exact calibration are held fixed. A
world-plugin sidecar captures base and depth-sensor pose in simulator time.
Compare existing causal TF versus this pose sampled at image exposure.
Primary analysis holds the exact TF-valid frame set fixed. Report additional
oracle-only frames as coverage diagnostics. Use stock Phase 2.3 extraction and
estimator gates. No field labels or dimensions enter reconstruction.
Register spawn-relative pose to field only for independent scoring. Compare
angle, spacing, lane phase/identity, endpoints, field-wide deviation, coverage
and centreline clearance. After each geometry estimate, compare planner-only
inferred limits versus supplied boundaries/ends/headlands. Do not repair row
association via known crop geometry. Compare native geographic displacements to
world motion using projected WGS84 and measured antenna origin conventions.
One capture per track, optional repeat for invalid capture. No physical network.
