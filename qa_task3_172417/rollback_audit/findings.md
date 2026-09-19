# Further investigation

Source: `20260919_172417_9c43b6 (3).csv`, runs segmented by mode and task-time reset.
Firmware was not changed. See `analyze_dynamics.py` and `dynamics.json` for the
reproducible approximate dynamic fits and `rollback_negative_peak.csv/png` for
the event in rollback run 8.

## Original return peak (run 8)

At 53.33 s the estimated velocity is -104.63 mm/s and the velocity feedback
term is +2.39 degrees before the overall 1.5 gain. By 53.45 s that term is
-2.99: the requested motor angle is about 44.39 degrees, but the limited target
is 37.29 and encoder angle 36.00. Thus the controller has already changed its
request while the limiter and actuator still lag. Estimated velocity slows to
about -24 mm/s before error reaches -19.714 mm at 53.845 s.

The sampled command derivative is dominated by the velocity term: run 8,
12–60 s, fresh valid samples: RMS raw-output derivative 46.70 deg/s;
velocity-term contribution 43.99, position contribution 5.80, acceleration
feedforward contribution 3.93. These are sparse-sample differences, not the
full control-rate derivative and not proof that the velocity estimator is wrong.

## Large offset in experimental runs

No significant wrong-sign motor command was found in runs 4–8 over 12–60 s:
for moving rows with |angle_error + pre_out| > 1 degree, signed motor frequency
agrees with the combined request. Sampling cannot exclude intersample errors.

Position offset inferred from p_out is about +8.2 mm in all those runs.
The acceleration/angle slope in approximate a=B*angle+c+D*v fits stays negative,
with similar magnitude, while -c/B shifts. Five/nine-point local polynomial
fits excluding |position|>85 mm give effective zero angles approximately:
run 4: 38.45–38.57; run 5: 31.33–31.71; run 6: 31.25–31.80;
run 7: 31.66–32.14; run 8: 36.41–36.48 degrees.
Additional checks restricted to central positions and angle alignment shifts
of ±100 ms retain the between-run shift. Direction-restricted fits are less
stable. These are closed-loop, differentiated 10 Hz measurements: this is a
clue about changed effective bias, NOT a calibrated physical horizontal angle.
Mechanical state, encoder reference, vision geometry and unmodelled dynamics
remain possible explanations. Do not write these fitted angles into firmware.

Runs 5/7 repeatedly reach about -102 mm then reverse around phase 2.55–2.59 s.
Run 7's twelve negative extrema over 12–60 s are -103,-102,-102,-102,-102,-103,
-102,-101,-102,-103,-102,-104 mm. In one event the estimated velocity changes
from -77.74 to +112.78 mm/s in about 0.2 s. This may be a mechanical boundary,
vision effect, or repeatable controlled reversal; collision is not established.
The MCU Task 3 path contains no explicit reversal rule at -100/-102 mm.

The increment-based encoder angle is reset to the boot position. The source
also exposes Encoder_GetPwmAngle (absolute PWM) but the current CSV does not
record it. Absolute versus relative angle, if PWM is wired and valid, would
distinguish a reference shift without relying on a visual level check alone.

Keep rollback firmware as baseline. Outstanding evidence: whether -100 mm is a
physical boundary; absolute-angle/relative-angle relation across resets; and
full-rate control/physical pulse timing if the software path remains suspect.

## User-confirmed boundary contact

The user subsequently confirmed physical contact near -100 mm. Thus the repeated
negative turnarounds in runs 5/7 cannot be interpreted as free-motion controller
responses. The approximate dynamic fits above are additionally contaminated by
collision and its aftermath, including smoothing-window spillover. They must
not establish a changed physical zero or provide new control parameters.

Run 5 first reaches <=-99 mm at 2.493 s; run 7 at 2.552 s. Position is already
far behind the reference before that first contact: run 5 at 1.19 s is +27 mm
with about +49 mm error, run 7 at .96 s is +31 mm with about +49 mm error.
Therefore the first collision does not explain the initial positive-side deficit;
it then contaminates the subsequent periodic response. Run 8 does not reach
<=-99 mm in its entire 63.841 s capture. The old run 4 eventually reaches that
threshold at 1674.716 s, so even its long run is not uniformly contact-free.

Confirmed chain for the anomalous runs: large pre-contact position deficit,
negative boundary contact, rebound, subsequent feedback corrections.
The reason for the pre-contact deficit remains unresolved. The original run-8
return peak occurs without this contact and remains a separate dynamic issue.
