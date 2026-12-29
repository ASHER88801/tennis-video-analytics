# Validation and Known Limitations

## Summary

The project combines three kinds of evidence: synthetic scenes with known ground truth, manually labeled real-video events, and officially displayed serve speeds. Results should be interpreted with their sample sizes and development history in mind.

| Test | Ground-truth source | Result | Error summary |
|---|---|---:|---|
| Seven higher-quality synthetic camera cases | Simulator event log | 60/60 detected, 0 false positives | Per-case median speed error 1.1–4.1 km/h; per-case median landing error 0.08–0.23 m |
| 33-second real rally | External manual bounce labels | 23/23 bounce events recovered | Median landing error 0.26 m; 4 shots above 1 m |
| Six real-clip timing benchmarks | Manual review of hit/bounce timing | 19/21 events recovered, 3 false positives | Some clips remain visually ambiguous; ambiguous intervals are excluded where marked |
| Six real serves | Displayed official speed | 6/6 detected | Absolute relative error 1%–13% |

Six serve comparisons:

| Official (km/h) | Estimated (km/h) | Relative difference |
|---:|---:|---:|
| 172 | 177 | +3% |
| 210 | 208 | -1% |
| 169 | 164 | -3% |
| 172 | 166 | -4% |
| 138 | 125 | -9% |
| 156 | 176 | +13% |

## Low-camera stress test

Two additional synthetic low-camera cases were run separately after translating the repository paths:

- `behind_low_107`: 5/8 strokes recovered, 1 false positive
- `side_low_108`: 4/8 strokes recovered, 1 false positive

Combined result: **9/16 strokes recovered and 2 false positives**. These cases are not included in the 60/60 summary above.

## Benchmark interpretation

- The synthetic 60-stroke set provides clean geometric ground truth and exact event logs. It does not reproduce all real-camera effects such as lens distortion, rolling shutter, motion blur, sensor noise, compression artifacts, and crowd or adjacent-court distractions.
- Several real-video benchmark clips were used during algorithm development. Their scores should be treated as regression benchmarks, not a fully independent estimate of field performance.
- Small timing errors can cause large speed changes. This is especially important near impact and first bounce.
- Some shots have a directly visible bounce, while others are extrapolated. Extrapolated values generally carry larger uncertainty.
- The heuristic `±` speed value in the interface reflects selected timing and hit-height sensitivities. It is not a calibrated 95% confidence interval.

## Reproducibility

`node eval.js` uses cached candidates and does not need FFmpeg. The original personal practice-clip cache is omitted from this public repository for privacy and removed from the default evaluation list.

`node test.js` performs video decoding and court detection and requires FFmpeg. It covers court localization at ten image viewpoints and full analysis of included synthetic test videos. Full end-to-end timing can be substantially longer than cached evaluation.

## Practical failure modes

- Camera height below approximately 1.8 m, severe occlusion, or strong compression
- Camera motion, zoom, cuts, or unreliable frame timestamps
- Very small or visually merged ball observations
- Ball crossing a crowded background or another ball on a nearby court
- Wide-angle distortion, since the current pinhole camera model assumes negligible distortion

For training use, always review overlays and use manual correction before treating the numbers or exported video as ground truth.
