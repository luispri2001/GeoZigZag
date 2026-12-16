# Acquisition freeze and Neon handoff

The reference implementation is Phase 2.9 at commit `7e22004`.
Keep the acquisition sequence, localization, geometry and planner gates
fixed until the live Studio survey workflow is available for operator
review. Integration work may consume the advisory interface and replay
archived examples. Resuming acquisition experiments or changing the
method requires a separate operator decision.

## Frozen acquisition guidance

1. Check RGB-D calibration, timing and local pose before acquiring data.
2. Start with an oblique view spanning several rows. Survey transversely
   from the headland and evaluate observed common longitudinal support.
3. If common support fails, ask the operator for a view facing along the
   same row family. Review the fit again after reorientation and a short
   observation. Treat further longitudinal travel as a separate review
   decision based on remaining evidence.
4. Review the operator-supplied boundary, crop ends and usable headlands
   before planning. Use the existing planner checks on a candidate route.

In the wide simulated field, reorientation and observation passed the
0.80 m shared support gate in two approaches before appreciable additional
travel. This is a replay result. The sample set does not establish a
fixed minimum survey, an automatic stop rule or physical mission safety.

## Neon consumer contract

Use [the CLI and API instructions](../../experiments/phase29/README.md)
and [the v1.0 schema](../../experiments/phase29/guidance.schema.json).
The module is `experiments.phase29.guidance`. Run it against a fit using the
same reconstruction configuration. It emits one JSON object. Consume
`kind=geozigzag.survey_guidance`, `schema_version=1.0`, `status`, `reason`,
`observation` and `evidence`. Keep unrecognized versions or statuses in
operator review. The schema requires `shadow=true` and
`mission_approved=false`. A distance deficit describes observed geometry.
It carries no command semantics. Render geometry readiness as constraint
review and preserve the planner's independent abstention decisions.

The [evidence bundle](https://drive.google.com/file/d/11Qc_tXc7zzeXaNwOLSm_KwH91d8Qpaxp/view)
includes `reference-guidance.json` (request an along-row view),
`ready-guidance.json` (review mission constraints), checkpoint fits, scores,
failed runs and checksums. These two examples are suitable for consumer
contract checks without a recording or a running simulator.

## Scientific references

- [Phase 2.5 adaptive proof of concept index](https://drive.google.com/file/d/16EBRP2MogSKn25SeE2417-rnvRJ9HrIL/view)
- [Phase 2.6 unified survey index](https://docs.google.com/document/d/1x-30lTd2Qo_sFxqDgltH51zmJ9-cQiSg/edit)
- [Phase 2.6 viewpoint comparison](https://drive.google.com/drive/folders/1bJOPUybbw6y2YM_fsa9lje5lYJeb6dC7)
- [Phase 2.7 pose isolation](https://drive.google.com/drive/folders/1QjevD9n3k3KBrTiLy4J8WNA9-S-kCgqY)
- [Phase 2.8 practical localization](https://drive.google.com/drive/folders/1JQZGbQ3ZAjiuPUw8XZ1QpcsCRs7jVzev)
- [Phase 2.9 complementary observations](https://drive.google.com/drive/folders/1OxK848EwE2gAYbbdM6s_OmC-8jrDYc2t)
