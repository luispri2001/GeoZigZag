# What L0 measures and what it assumes

The Phase 3B active fit receives local FLU points, applies each recorded pose
once, estimates ground height in radial slices and searches parallel bands
within ±30° of the first heading. The nominal low band is 0.05–0.36 m with
sparse-data fallbacks. It selects points within 0.18 m of each offset.
When at least six samples are available, gaps above 1.5 m separate segments
and the segment with most points survives. Its extrema are the individual
spans. Lateral bilateral balancing adjusts row centers. It does not repair
truncated endpoints. Per-row extremal support is a geometric proxy with no
free-space or confidence guarantee.

The separate geozigzag.longitudinal.assess function uses survey coordinates.
It defines the common end at the 75th percentile of fitted row ends and length
relative to the median start. With reliable finite spans it requires forward
range for the end plus 0.85 m, fewer than two continuation hits past 0.75 m,
two terminal hits per row within ±0.77 m of the common end, and four floor
points in at least one view. The floor window extends 0.30–2.35 m beyond the
common end and 0.50 m outside both extreme offsets. Aisle soil qualifies.
There is no requirement for continuous soil behind each row.

The independent mask reconstruction matched the original pooled counts in all
24 final records. Across 17 shared confirmations (66 rows) there were 555
pooled returns. Only 264 lay within 0.25 m of a row and 16/66 rows received
none within that corridor. The shared estimate has median absolute error
0.142 m on those 66 ends, with no shortfall exceeding the 0.85 m exit margin.
The corresponding individual spans have median absolute error 0.083 m,
yet six shortfalls exceed 0.85 m in five sessions. See
[shared.csv](experiments/phase4b1b/shared.csv). The 0.85 m comparison is a
diagnostic length check only. No trajectory or collision guarantee follows.

This distinction explains how a strong median coexists with weak observability.
The global estimate exploits approximately aligned ends. It does not supply
independent evidence of uniform ends on a staggered field. Manual length edits
and any external scene geometry were excluded. L1 and L2 reuse the inferred
row frame and measured returns, never the deterministic length as another
sensor. The paired planning probe holds the transverse fit fixed and uses a
common envelope only at the planner boundary. A planning envelope cannot close
a row-level evidence deficit.

## Diagnostic examples

* D06 individual errors of −4.895 and −3.114 m follow the longest-segment
  selection. Recovered low-band extrema differ from the last stems by +0.067
  and +0.034 m. All four far rows lack qualifying soil. An isolated weed can
  mimic continuation, so extremal support alone is insufficient.
* D11 auto11 becomes transversely ready at view 14. Support still falls
  4.43–5.05 m short on the three rows. At view 27 the third is 1.540 m
  short. At view 28 its error falls to −0.016 m and L0 confirms. Dropping
  that view changes the largest support by 1.524 m and revokes L0 confirmation
  in both the fixed and refitted analyses. No recovered limit is certified.
* D11 repeat11 has a 1.804 m individual shortfall despite common confirmation.
  Unequal ends were additionally exercised synthetically with different
  terminal supports and independent ground evidence.

![D11 support and prior perturbation](experiments/phase4b1b/sensitivity.png)
