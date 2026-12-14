# Verify-before-report magnetic indoor positioning: three techniques from HPASSKit

Dawei Zhang · Technical report, first published 2026-12-14 · Reference implementation: this repository (HPASSKit, Apache-2.0)

## 摘要（中文）

本报告公开 HPASSKit 里三项我们认为可能是新的做法，目的是让它们成为公开的现有技术（防御性公开），任何人都可以自由使用。

1. **先预测、后验证的冷启动**：序列匹配给出的候选位姿先冻结，只用锚点之后新来的、独立的读数去检验；领先必须经得起删掉任意一个观测；再在整张地图上搜同一条轨迹的远处「磁场分身」，有分身就否决。验证通过之前不报位置。
2. **同地多姿态硬铁偏置标定（SamePlaceBiasCalibration）**：同一地点、不同手机倾角的两次读数，去偏后的总场强和竖直分量必须相等；把这个条件展开后对偏置是线性的，闭式求解，不需要已知场强，也不需要绝对航向；用空间留出块验证后才采用。
3. **按可观测性门控的采集一致性着色**：两段采集重叠且对得上，还不够标「绿」；必须把一段平移 75 cm 后残差明显变大（≥ 0.5 µT），并且这种「能看出错位」的重叠累计 ≥ 3 m，否则标「灰」（磁场太平，无法验证）。

各项都列出了我们知道的相关现有技术。我们没有做过正式的专利检索。

## Abstract

HPASSKit localizes a phone indoors from a magnetic-field map, pedestrian dead reckoning (PDR)
and floor-plan walls, without any infrastructure and without asking the user for a start point.
Most of its building blocks are standard. This report describes three techniques that we have
not found in the literature in this form. We publish them so that they are prior art and free
for anyone to use. The Swift source in this repository is the reference implementation;
file names are given for each technique. Numeric thresholds are the current defaults and are
illustrative, not part of the idea.

Common setting: a smartphone records gravity-aligned 3-axis magnetometer readings while the
user walks. A survey has produced a map-frame vector field **F(p)** (µT, along map +x, map +y
and vertical up) over the walkable area. PDR gives a relative trajectory in an unknown frame.
A cold-start pose maps the PDR frame into the map with a yaw, a scale and an endpoint.

---

## 1. Predict-then-verify cold start with remote-alias veto

Files: `Magnetic/VectorColdStartAssist.swift`, `Magnetic/VectorForwardCheck.swift`,
`Magnetic/SegmentedVectorAliasGuard.swift`, `Eval/VectorForwardReplay.swift`,
`Magnetic/SegmentedVectorMatcher.swift`, `Magnetic/VectorSequenceIndex.swift`.

### Problem

Magnetic sequence matching from an unknown start can produce a confident but wrong fix:
indoor fields are flat over long stretches and repeat (perceptual aliasing). A matcher that
fits a window of readings and reports the best fit uses the same data to choose the
hypothesis and to judge it, so its confidence is optimistic exactly in aliased places.
In a retail setting a wrong initial fix is worse than no fix.

### Method

1. **Propose.** A coarse index over pooled 1 m map cells and a segmented matcher fit the recent
   window of gravity-aligned vector readings and PDR displacements. Each fit is a pose
   (yaw, scale, endpoint) plus a per-axis constant bias. The matcher returns a ranked shortlist
   of at most 8 poses and a status; only a `unique` result with at least one rival opens a review.
2. **Freeze.** The shortlist is frozen at the anchor time *t₀*. No hypothesis is refit after
   this point; every later PDR displacement is pushed through each frozen pose unchanged.
3. **Verify forward, on new data only.** After 1.2 to 3 m of further walking, the review takes
   points spaced ≥ 35 cm along the post-anchor path, with fresh magnetic readings (≤ 250 ms old)
   at ≥ 80 % of them and at the endpoint. For each frozen hypothesis it predicts the field from
   the map at the projected positions, rotates the observed readings by that hypothesis's yaw,
   adds its frozen bias, and computes the RMS residual. The lead is confirmed only if
   - the lead's RMS is ≤ 6 µT and every projected segment stays clear of walls;
   - no rival is better on the *same* set of observations;
   - the lead beats every rival by max(0.5 µT, 25 % of the lead's RMS);
   - the sign of the lead survives deleting any single observation (otherwise wait for a
     second distinguishing point);
   - a rival that cannot be scored (map gap, invalid geometry) blocks confirmation rather than
     being ignored. Rivals that walk through a wall are dropped.
   Any PDR gap, clock fault, magnetic blackout longer than a bounded bridge, or too much
   motion ends the review without a fix.
4. **Remote-alias veto.** Independently of the shortlist, the current lead's path is
   compared with the map field at the same relative positions and scale anchored at every
   other place in the map, with one extra global rotation (estimated from the strongest
   horizontal sample, then cardinal angles as fallback). If any place ≥ 1.5 m away
   reproduces the path within 0.5 µT per axis (after a 1.5 µT coarse screen), the fix is
   vetoed (`remoteAlias`). Incomplete coverage or an exhausted search budget also vetoes.
5. **Vote and hand off.** Several reviews may be open at once. Confirmations whose evidence
   windows overlap cannot vote twice; any pair of confirmed poses that disagree vetoes the
   tick. Only then is the verified pose offered, once, to the particle filter as a cold-start
   handoff. The assist never moves a filter that already reports a fix.

The key property is that the evidence used to accept a hypothesis is disjoint from the evidence
used to generate it, the rival set is fixed before that evidence arrives, and a whole-map
search for look-alike places runs before anything is shown.

### Prior art we know of

- Global magnetic localization with particle filters: Haverinen & Kemppainen, *Robotics and
  Autonomous Systems* 2009; Frassl et al., IROS 2013. Monte Carlo localization and the
  kidnapped-robot problem: Fox, Burgard, Dellaert & Thrun, 1999.
- Magnetic sequence matching (DTW and variants): Subbu, Gozick & Dantu, *LocateMe*, ACM TIST 2013,
  and many later works.
- Hypothesize-and-verify with held-out data: RANSAC (Fischler & Bolles 1981); sequential
  hypothesis testing (Wald, SPRT, 1945); multiple-hypothesis tracking (Reid 1979).
- Loop-closure and place-recognition verification in SLAM (temporal-consistency and geometric
  checks, perceptual-aliasing handling).

What we believe is specific here: the combination, for phone magnetic cold start, of a frozen
pose shortlist, forward-only verification with a leave-one-out lead test and same-observation
rival scoring, and a whole-map remote-copy search of the fitted path that vetoes the fix.

---

## 2. Same-place hard-iron bias calibration from tilt diversity

Files: `Magnetic/SamePlaceBiasCalibration.swift`, `Magnetic/HardIronCalibration.swift`.

### Problem

A phone's magnetometer carries a device-frame hard-iron bias **b** that drifts with accessories,
cases and time. Classical calibration needs the user to rotate the phone in one place
(ellipsoid fitting on a constant field magnitude) or needs a known reference field. Survey
walks give neither: the field changes from place to place, and the phone's absolute yaw is not
known accurately enough to compare vector components across visits.

### Method

Take pairs of readings **m₁**, **m₂** at (nearly) the same place, from any sessions of the same
physical device, whose gravity directions (unit "up" vectors in the device frame) **u₁**, **u₂**
differ by at least 0.22 (about 13°). At one place the true field is the same for both
readings, so after removing the bias two yaw-invariant quantities must agree:

- total magnitude: |**m₁** − **b**| = |**m₂** − **b**|
- vertical component: (**m₁** − **b**)·**u₁** = (**m₂** − **b**)·**u₂**

Squaring the first and cancelling |**b**|² gives a linear equation,
2(**m₁** − **m₂**)·**b** = |**m₁**|² − |**m₂**|². The second is already linear,
(**u₁** − **u₂**)·**b** = **m₁**·**u₁** − **m₂**·**u₂**. Every pair therefore contributes two
rows of a 3×3 linear least-squares problem for **b**. No field magnitude, no yaw, and no map
are needed; the field may differ arbitrarily between places.

Implementation details that make it safe to apply automatically:

- Pairing: readings within 35 cm and in the same 2.4 m block, with no wall between them
  (checked by a caller-supplied predicate); within-session pairs separated by ≥ 1.5 s and (for ARKit height) ≤ 35 cm vertical difference.
  At most 4 diverse pairs per 1.2 m place, so one posture burst cannot dominate.
- Conditioning gate: smallest/largest eigenvalue of the normal matrix ≥ 0.02, and enough
  absolute information per place; otherwise reject (`poorConditioning`).
- Robust refinement: five reweighted iterations with the magnitude rows rescaled to µT, then an
  inlier refit (pair residual ≤ 7 µT) that may move the estimate by at most 4 µT.
- Spatial hold-out: places in a fixed checkerboard of 2.4 m blocks are held out, and fit places
  within 1.2 m of them are dropped. A session is calibrated only if it appears in at least two
  held-out places. The fit is accepted only if held-out median residual ≤ 3 µT and P90 ≤ 6 µT,
  it does not regress against the previous bias on any session, and the corrected field
  magnitude is physically plausible (10–140 µT for ≥ 80 % of readings).
- Device identity: one bias per physical device; unknown devices are fitted per session.

### Prior art we know of

- Ellipsoid / sphere fitting for hard- and soft-iron calibration (e.g. Vasconcelos et al.,
  *IEEE TAES* 2011; Renaudin, Afzal & Lachapelle, *J. Sensors* 2010).
- Magnetometer calibration using inertial sensors and the constant-magnitude or known-dip
  constraint (e.g. Kok & Schön, *IEEE Sensors J.* 2016).
- Joint magnetic-field SLAM with sensor self-calibration, where bias is a state in a map
  estimate (e.g. arXiv:2409.01242 and related Gaussian-process magnetic SLAM by Kok & Solin).

What we believe is specific here: using revisits of the *same place at different tilts* in a
spatially varying field, with the yaw-invariant pair (magnitude, vertical component) turned
into a closed-form linear system, gated by spatial hold-out before it is applied.

---

## 3. Observability-gated survey consistency grading

Files: `Magnetic/SurveySegments.swift` (scalar |B| and vertical), `Magnetic/SurveyVectorConsistency.swift`
(3-axis map-frame).

### Problem

When several survey walks cover the same corridor, tools usually colour a segment "consistent"
when its readings agree with the overlapping walks. In a magnetically flat area, a segment
placed a metre off also agrees, so "consistent" says nothing about whether the position is right.
Surveyors then trust maps that were never actually checked.

### Method

Grade each survey segment against other sessions on a 50 cm grid (mutual-nearest cell matching
within 35 cm, residual = median absolute difference after removing the segment's own residual
offset). Then, for each overlapping pair, measure **contrast**: shift the segment by 75 cm in
each of 8 directions, recompute the residual on shifts that keep at least 70 % of the overlap,
and take the median increase over the unshifted residual.

- **Green** requires the residual to be within the agreement threshold *and* at least 3 m of
  overlap whose contrast is ≥ 0.5 µT ("verifiable overlap").
- Overlap that agrees but has lower contrast, or less than 3 m of verifiable overlap, is
  **gray** with a `flat` flag: present and agreeing, but it cannot tell a misplaced segment
  from a correct one.
- Yellow and red mark residuals above the agreement thresholds; a suggested shift is offered
  only if its minimum is unique (no place farther than the probe distance within 10 % of the
  best) and not on the search boundary.
- The 3-axis variant uses the same rule on map-frame vector residuals and reports per-axis
  residuals and contrast.

The point is that "verified" means the data could have detected a placement error of the probe
size, not merely that the data agree.

### Prior art we know of

- Localizability and observability analysis in robot localization (Fisher-information or
  degeneracy measures for scan matching).
- Magnetic map quality and distinctiveness measures (field gradient, local variance) used to
  predict where magnetic positioning will work.
- Survey and crowdsourced-map consistency checks that compare overlapping traces.

What we believe is specific here: gating a "verified" survey label on a counterfactual shift test
(contrast of the residual under a fixed probe displacement) and a minimum length of such
verifiable overlap, with a distinct "flat" outcome instead of a pass.

---

## Notes

- Everything else in HPASSKit (particle filter, PDR, wall constraints, vector field
  interpolation, sequence index, routing) is standard and implemented from the literature.
- We have not performed a formal patent search. If you know of earlier publications of these
  techniques, please open an issue and we will cite them.
- No venue data is published. Unit tests use synthetic maps and walks.

## License

Text: CC BY 4.0. Code: Apache-2.0. Copyright 2026 Dawei Zhang.
