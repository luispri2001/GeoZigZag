# Workstation CPU profile

Linux x86_64, Intel Core i7-13700KF, Python 3.10.12, NumPy 1.24.2,
four worker processes, OMP and OpenBLAS limited to one thread per process.
481 prefixes over 24 archived simulations, 9–39 acquisitions per run and
3–8 rows. Grid spacing 0.10 m over ±35 m, two ends per row, 800 joint draws,
seed 42. Wall clock measured with perf_counter. These are host observations.

| Stage, milliseconds | Median | P95 | Maximum |
|---|---:|---:|---:|
| Existing active_fit refit, separate pass | 175.46 | 483.45 | 685.02 |
| Adaptation, including basis rebuilds | 2.65 | 9.66 | 109.97 |
| Shared transverse refit from cached observations | 0.53 | 1.47 | 1.82 |
| Incremental endpoints | 0.60 | 1.63 | 34.00 |
| Dry-run GPS planning and path classification | 1.31 | 2.59 | 3.20 |
| Analytical and joint risk | 2.04 | 4.60 | 5.50 |
| Decision | 0.28 | 0.58 | 0.88 |
| Total cached-input cycle | 8.02 | 17.95 | 155.15 |

The cycle excludes NPZ decoding, anchor metadata loading, original feature
extraction, truth scoring, logging and omission experiments. The 54 basis
initializations or changes include replay of earlier observations when needed.
Three cycles exceeded 60 ms. The synthetic cached risk and decision test with
16 offered actions passed 60 ms. This is not a hard real-time bound.
Peak worker RSS was 198,132 KiB (193.5 MiB), including archive loading,
Python imports and scoring from earlier jobs. It is not incremental model
allocation or aggregate process-tree memory. No embedded extrapolation.

The [convergence study](experiments/phase4b1/convergence.csv) uses 24 seeds
at each sample count, isolating a known Bernoulli omission hazard in an
otherwise valid synthetic plan. At 2% and 5%, RMSE was 0.454 and 0.711
percentage points at 800 draws, falling to 0.107 and 0.216 at 12,800.
Mean 95% Wilson widths at 800 were 1.994 and 3.073 points. Numerical
error is material. The optional screen uses 1,024 iid draws and a new 4,096
draw batch for overlapping intervals. Fixed 800 is retained for comparable
historical diagnostics. No Wilson coverage claim applies after adaptive
resampling or to physical failure. Randomized quasi-Monte Carlo would require
different error estimation.
