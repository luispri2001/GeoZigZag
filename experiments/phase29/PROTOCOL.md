# GZZ-P29 | Complementary longitudinal support
Phase 2.8 wide scene seed 42, immutable archived reference and original fit.
Hypothesis: after the oblique-plus-transverse prefix, a view facing along
the rows followed by a short pass can increase common contiguous support
from 0.512 m to the inherited 0.80 m. Two controlled runs. (1) repeat
the full 3.2 m commanded transverse prefix then add an exterior along-row
view/pass. (2) turn into a central gap after the shorter 1.65 m transverse
prefix, then add the same pass. Both include a rotate-only checkpoint
before translation. Simulated command length 2.0 m along row in both.
No tuning of pose, perception, planner or adaptive thresholds.

Use identical stock wheel/IMU replay and fit gates. Compare prefix, facing
stationary, then +0.25/0.5/1/1.5/2.0 m and complete. Keep first missing
distance checkpoints unavailable. Compare a transverse-only control at
matched estimated total travel and matched elapsed time where available.
A first ready checkpoint is retrospective, conditional on later stability.
Report wall identities, span, travel, time, pairs, boundary-conditioned
route proxies and all abstentions. If the stationary checkpoint passes,
distinguish benefit of heading/dwell from extra travel. Repeat only failed
recording, not a failed estimate. Keep simulator truth exclusive to scoring.
Simulated paths are predetermined, local domain 221 only. Guidance output
is a read-only JSON contract for Neon, never a motion command or mission grant.
