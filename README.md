# AndroidFilter

A native (C++) IMU + GPS dead-reckoning Kalman filter for Android, built so
that Android's own process/thread scheduling can't degrade it, and exposed
so **any app on the device** can consume its position/velocity output
without running its own copy of the fusion engine.

## Why native code, specifically

"Run outside the Android OS" isn't literally possible for a normal app
without rooted/custom hardware (see the CHRE alternative below), but the
underlying goal -- keep the filter from being throttled or deprioritized --
is achievable within a regular app:

| Concern | Mitigation | Where |
|---|---|---|
| Dalvik/ART GC pauses and JIT warmup jitter | Filter math and the IMU read loop are pure C++ (NDK), not Kotlin | `app/src/main/cpp/` |
| Per-sample JNI/Java sensor callback overhead | Reads the IMU via the NDK's `ASensorManager`/`ALooper` C API directly, not `android.hardware.SensorManager` | `sensor_engine.cpp` |
| CPU scheduler starving the filter thread under load | Sensor thread requests `SCHED_FIFO`, falling back to the highest "nice" priority apps can set without special permission | `realtime_thread.cpp` |
| Doze / App Standby freezing the process in the background | Runs inside a foreground service (`FOREGROUND_SERVICE_TYPE_LOCATION`), which keeps the process at `FOREGROUND` importance | `DeadReckoningService.kt` |
| Battery-saver-driven CPU/network restrictions | User-triggered `ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS` shortcut | `MainActivity.kt` |
| Thermal CPU frequency throttling under sustained load | `Window.setSustainedPerformanceMode(true)` | `MainActivity.kt` |

None of these is a hard real-time guarantee -- a non-privileged app can't get
true `SCHED_FIFO` on stock Android, and Doze/thermal policy is ultimately the
OS's call. They're the full set of levers a normal (non-rooted, non-system)
app actually has.

**The one architecture that gets you fully off the main AP/Android OS** is a
[CHRE](https://source.android.com/docs/core/interaction/contexthub) nanoapp
running on the phone's dedicated low-power sensor hub/DSP. That requires
vendor toolchain and firmware support and only works on a subset of devices
(e.g. Pixel-class phones); this project deliberately doesn't take that path
so it runs on any Android 8.0+ (API 26+) device.

## What the filter estimates

3D position and velocity (dead reckoning), in a local East-North-Up (ENU)
frame, meters and m/s:

- **Prediction**: a 9-state constant-acceleration Kalman filter
  (`KalmanFilter9D`, `kalman_filter.cpp`) tracks position, velocity, *and*
  an accelerometer bias estimate, at IMU rate (up to the device's max
  sensor rate). `predict()` takes the raw, un-rotated accelerometer reading
  plus the attitude estimate's current rotation matrix, and internally
  subtracts its own bias estimate *before* rotating to world frame and
  removing gravity -- bias lives in the sensor's own body frame (where it's
  physically real and stays constant as the device rotates), not world
  frame.
- **Accelerometer bias estimation**: every other correction below (ZUPT,
  PDR, GPS position/velocity) is, underneath, a symptom fix -- it corrects
  the position/velocity error bias caused, without addressing the bias
  itself. Because bias is now part of the *jointly estimated* state, those
  same corrections also refine the bias estimate through their shared
  covariance, so each one leaves *future* predictions better rather than
  just patching the current one. This is the standard fix for the
  "unbounded quadratic position error while moving without GPS" problem:
  it doesn't eliminate the error, but it shrinks the effective bias driving
  it, session over session.
- **Correction**: GPS fixes (position, and speed+bearing when available)
  pull the estimate back toward ground truth at whatever rate the GPS
  provider delivers (typically ~1 Hz). The *first* fix anchors the local ENU
  origin for that tracking session and seeds the filter's initial state --
  see "Starting without a live GPS fix" below for how that first fix is
  obtained.
- **GPS position outlier gating**: every position fix after the first is
  checked against the filter's own current uncertainty (a chi-squared test
  on the Mahalanobis distance between the fix and the estimate,
  `KalmanFilter9D::updateGeneric3`) before being applied. This exists
  because GPS multipath/urban-canyon error routinely reports a deceptively
  tight accuracy while actually being tens of meters wrong -- without
  gating, the filter just snaps straight to it, which looks like the
  reported position "teleporting." A fix that fails the test is dropped
  (logged, not applied) rather than trusted; after 3 consecutive rejections
  the filter's position and velocity uncertainty are *inflated* and the next
  fix forced through, so a real, large change (the estimate having genuinely
  diverged, not a one-off bad fix) doesn't get rejected forever. The
  inflation is the part that matters, and it was missing at first: the
  Kalman gain is `P/(P+R)`, so simply disabling the gate on a filter that
  believes it is accurate to a metre while sitting twenty metres away moves
  it only about a tenth of the way to the fix, and it is straight back
  outside the gate on the next one -- see "Filter divergence and gate
  lockout" below. GPS velocity updates, ZUPT, and PDR are deliberately
  *not* gated -- ZUPT and PDR each exist specifically to correct an
  already-diverged estimate using evidence outside the state itself, so
  gating them would reject the correction exactly when it matters most; see
  the `gate` parameter's doc comment in `kalman_filter.h` for the full
  reasoning. The origin-establishing fix itself is never gated either (no
  prior state exists to compare it against yet) -- so if *that* fix was
  inaccurate (a "cold" first GPS lock, or a stale/network-based last-known-
  location seed), gating is also skipped for the next
  `kMinPositionFixesBeforeGating` (3) fixes after it, letting the estimate
  actually settle onto real GPS data before outlier protection takes over.
  Without this, a bad anchor could get "protected" by the same gate meant to
  reject bad data, since accurate fixes correcting it would themselves look
  like implausible outliers relative to the bad anchor.
- **Zero-velocity update (ZUPT)**: between GPS fixes, if the accelerometer
  magnitude's rolling variance stays below a threshold for ~0.75s, the
  device is treated as stationary and a `{0,0,0}` velocity pseudo-measurement
  is applied. This bounds drift for the common "stopped at a light / paused"
  case, which would otherwise accumulate silently from accelerometer bias
  during a GPS gap. It is *not* the classic foot-mounted-IMU stance-phase
  ZUPT (a phone in a hand or pocket is never truly motionless mid-stride the
  way a shoe is during stance) -- it only catches the device actually
  stopping, not gait-cycle-level corrections while still walking.

  Sustained low variance is treated as *sufficient* evidence on its own. An
  earlier version additionally refused to fire for 0.75 s after any step
  detector event, which sounds prudent and was actively harmful: step
  detectors chatter when a phone is handled while its owner stands still, so
  one false-positive step every 0.75 s vetoed ZUPT indefinitely -- velocity
  never got zeroed and integrated straight into position error, which
  presents as "I stopped but it still thinks I'm moving". It was redundant
  too: variance that low for that long cannot coexist with walking, since a
  real stride produces large swings well inside the window. For the same
  reason a step detected *while* the device reads as stationary is now
  discarded outright rather than driving PDR, since it can only be a false
  positive.
- **Steps are detected from the accelerometer, not from
  `TYPE_STEP_DETECTOR`.** The platform sensor proved unusable in the field.
  It is gated behind `ACTIVITY_RECOGNITION` on Android 10+, and it is
  typically implemented in vendor sensor-hub firmware, so it can also be
  absent or inert for reasons an app cannot see. Both failures are *silent*
  in exactly the same way: the sensor enumerates, `getDefaultSensor` returns
  it, enabling it succeeds, and no events ever arrive. Three logged walks on
  a stock Pixel -- including two with the permission granted -- produced 0
  step events across roughly 19 minutes of confirmed walking, a stride scale
  frozen at the uncalibrated 1.0, and horizontal speed reaching 34 m/s
  against a true 1.0-1.6 m/s, because nothing was left to bound velocity
  while walking. That invalidated every round of PDR tuning done before it,
  since PDR had never actually run.

  `StepDetector` (`step_detector.h`) replaces it: a hysteresis peak detector
  on |accel|, which this engine already consumes at full rate. It needs no
  permission, works on any device, and is magnitude-based rather than
  vertical-axis based on purpose -- reading the world-frame vertical
  component would make step detection depend on the attitude estimate, so a
  heading or tilt error would corrupt the one signal PDR needs to stay
  independent of it. The platform sensor is still enabled and still logged,
  but only for comparison: both sources appear in `step_detector.csv` tagged
  by `source`, and the diagnostics line reports `steps N (plat M)`, or
  `plat absent` where the device has no such sensor. Feeding both into PDR
  would double-count every footfall, so only ours drives it.
### Filter divergence and gate lockout

A 307-second logged walk in a straight line, GPS on throughout, showed the
reported position making large jumps while the GPS itself was clean. The
numbers separate the two cleanly:

| | raw GPS | reported filter |
|---|---|---|
| per-sample speed, median | 1.31 m/s | 2.75 m/s |
| per-sample speed, p90 | 1.77 m/s | 15.56 m/s |
| per-sample speed, max | 6.65 m/s | 59.88 m/s |
| deviation from a straight line, median | 2.9 m | 10.9 m |
| deviation from a straight line, max | 26.6 m | 55.1 m |

The GPS described a steady walk. The filter turned it into a track four
times less straight, with excursions to 60 m/s. **180 of 308 fixes were
rejected by the innovation gate**, and the acceptance pattern was inverted:
fixes reporting better than 5 m accuracy were accepted 33% of the time,
fixes reporting worse than 15 m were accepted 69% of the time. The filter
was systematically discarding its best evidence and keeping its worst.

That inversion is not a bug in the gate; it is what `d^2 = y^T (P + R)^-1 y`
does when `P` is a lie. A precise fix has a small `R`, so a given
disagreement produces a larger `d^2` -- correct behaviour if `P` is honest,
because a precise measurement that disagrees really is surprising. `P`
was not honest. The filter reported 0.5-2 m of position uncertainty while
actually sitting a median of 14-21 m from every fix, so accurate fixes
looked like ~20-sigma outliers and were dropped.

Two causes, both fixed:

- **Process noise was describing the wrong quantity.** It was set to
  0.08 m/s^2 as "sensor noise remaining after bias removal". What the model
  needs is the mismatch between the phone's measured acceleration and the
  pedestrian's actual motion, which during walking is dominated by gait --
  the phone bobs and swings by several m/s^2 around a body translating
  smoothly at 1.4 m/s -- plus gravity leaking through attitude error, where
  2 degrees of tilt alone contributes 0.34 m/s^2. Understating it by more
  than an order of magnitude made `P` grow far too slowly, which is what
  set the gate threshold impossibly tight. It is now derived per-sample from
  the rolling |accel| variance the stationary detector already computes,
  which is precisely "how hard is this phone being shaken right now".
- **The escape hatch could not actually rescue the filter.** It disabled the
  gate after 3 consecutive rejections but left `P` untouched, so the forced
  fix barely moved the estimate and the next three were rejected again. The
  rejection-run histogram is unambiguous: after the first minute, 54 of 83
  acceptances came after exactly 3 rejections. Almost nothing was being
  accepted on merit -- the sawtooth *was* the escape hatch, firing every
  four seconds for five minutes and never recovering. A run of rejections is
  now treated as evidence about the state rather than the measurements, and
  the uncertainty is inflated before the fix is applied.

Compounding both: PDR was offline for this walk (see the step-detection
section), so nothing bounded velocity while walking. The filter carried
5-18 m/s against a true 1.3 m/s, which is what drove the position out
between fixes in the first place.

The general lesson is worth stating plainly, because it cost several rounds
of tuning: **an innovation gate is only as trustworthy as the covariance it
divides by, and a filter that understates its own uncertainty will reject
the evidence that would have corrected it.** Gating needs an escape that
restores gain, not just one that waives the test.

### Step source: platform preferred, ours as fallback

Both detectors run; whichever is producing steps drives PDR, with the
platform's TYPE_STEP_DETECTOR winning while both are (see
`kPlatformStepTrustSeconds`). Never both at once -- that would double-count
every footfall, halving the step interval and doubling implied speed.

The platform sensor is preferred *when it delivers* because the OEM tunes it
against that specific device, which an app cannot match: a logged walk with
it working showed very regular step intervals (median 0.56 s, p10 0.50,
p90 0.64). `StepDetector` exists because it frequently delivers nothing at
all, silently -- not because it is bad when it works. Both sources are always
logged with their `source`, so a session shows exactly what each one saw.

That fallback ordering also contains a known weakness in our own detector.
Simulated standing still while *holding* the phone -- hand tremor and
postural sway, not a phone on a desk -- produced 104-185 false steps in five
minutes. Threshold amplitude alone cannot separate the two cases, because a
stabilised phone's walking signal is genuinely the same size as an
unstabilised phone's fidgeting; what separates them is rhythm. A
cadence-consistency test removes the false steps completely (0 in every
configuration tried) at about 1% cost to in-hand walking, but under
simulated interference it also suppressed the held-in-front walk entirely.
That simulation is not trusted enough to tune against -- real logged step
intervals are far more regular than it predicts -- so the change is being
held until an accelerometer stream from a real walk can settle it.

### Standing still is not the absence of motion

Leaving the stationary state is deliberately harder than entering it
(`kStationaryExitDurationSeconds`). A single variance spike is not evidence
of walking: shifting grip, or glancing at the screen, briefly clears the
threshold while its owner has not moved. On a logged 9-second standstill
only 140 of 180 filter rows were flagged stationary, and the 4 spurious
steps that drove the reported position 4.6 m all landed in the 22% that were
not -- the step-discard-while-quiescent guard was in place and simply was not
armed at the moment it was needed. Real walking clears the threshold
continuously, so requiring it to persist costs nothing there.

### The gait heading estimator was starved of the period it needed

`HeadingEstimator` is fed world-frame horizontal acceleration on every
accelerometer sample, but it used to be *queried* only in the final branch of
the step handler -- the branch that applies a PDR velocity correction. That
branch is skipped for as long as PDR is standing down to GPS, which is the
whole period GPS is available.

A logged walk makes the cost exact: not one gait heading existed before the
stride calibrated at t=190 s, and all 945 of them appeared in the 39 s
afterwards. So the estimator was blind through the entire stretch where GPS
course could have anchored its 180-degree ambiguity, and had nothing ready
for the moment GPS went away -- the only moment it exists for. It is now
evaluated on every step regardless of which branch follows, which also makes
it visible in `filter_state.csv` from the first step, so its accuracy can be
*measured* against GPS course instead of inferred.

The signal was never the problem. Running PCA over the logged accelerometer
trace, 61% of two-second windows clear the 2.0 anisotropy bar (median ratio
2.37), so a dominant axis of horizontal acceleration is usually there to be
found.

### The process noise was wrong by a factor of dt

This is the root cause of most of what came before it, and it went unnoticed
through every round of tuning because no test compared two sample rates.

Process noise was computed as `B * sigma^2 * B^T`, using the same control
matrix as the state propagation. That treats the acceleration noise as a
single impulse held constant across the step, so its contribution accumulates
as `N * (sigma*dt)^2 = sigma^2 * dt * T` instead of `sigma^2 * T`. It is
therefore wrong by a factor of `dt` on every block -- **four hundred fold at
this engine's 400 Hz** -- and, being rate-dependent, it made the same filter
differently confident on different hardware:

| | velocity variance after 1 s, sigma = 1 |
|---|---|
| old formula at 50 Hz | 0.020 |
| old formula at 400 Hz | 0.0025 |
| correct | 1.0 |

`Q` is now the exact discretization: `Q_pp = sigma^2 T^3/3`,
`Q_pv = sigma^2 T^2/2`, `Q_vv = sigma^2 T`. The world-frame rotation drops
out rather than being applied -- the noise is isotropic across the body axes
and `R (cI) R^T = cI` for orthogonal `R`.

A single symptom explains the whole history: `P` was so small that the Kalman
gain on every correction was near zero. On a logged walk the filter carried
0.73 m/s against a GPS-reported 1.31 while claiming about +/-0.13 m/s of
velocity uncertainty; a GPS velocity update that disagreed by 0.64 m/s moved
it by 0.06. The innovation gate rejecting 58% of good fixes, the
"force-through" escape hatch that barely moved the estimate, PDR corrections
producing no measurable velocity change at all -- all one bug.

Three tests now cover it, one of which would have caught it: velocity
variance after a second of dead reckoning must be the same at 50 Hz and
400 Hz, must equal `sigma^2 T` in absolute terms, and position variance must
grow as `T^3`.

The adaptive process-noise ceiling came down from 3.0 to 1.0 m/s^2 at the
same time, since the old value was partly compensating for the understated
`Q` and would now overshoot in the opposite direction. See
`kMaxAccelNoiseStdDev` for why the physics puts it near 1.0, and for how to
re-derive it from logged innovations now that there is a correct covariance
to fit against.

### A stride fit will happily learn from a car

Nothing in `StrideCalibrator` checked that a segment was *walked*. A segment
qualified on displacement, fix accuracy and a non-zero swing -- all of which a
car journey satisfies, since the step detector fires occasionally on road
vibration. The resulting `gpsDistance / pdrDistance` ratio is enormous and
runs the fit straight to the ceiling.

Observed in the field: the filter ran for a few hours, including a 17 km
drive, and a walk then began with the scale **pinned at 3.0**. That puts the
Weinberg step length at 2.49 m against a stride the same walk measures at
0.77 m -- 3.2x too long. Across a 133 s GPS gap PDR reported a 326 m path for
156 m of real walking and ended 119 m out. Both of the symptoms reported --
"position was off at the beginning of the walk" and "it seemed uncalibrated"
-- are that one number: pinned also means `calibrated()` is false, so the UI
said so.

Two changes:

- **A segment is rejected unless its distance-per-step is humanly
  plausible** (`kMinPlausibleMetresPerStep`..`kMaxPlausibleMetresPerStep`). A
  vehicle covers tens of metres per step; a walker well under two. The bounds
  are deliberately generous, because this is a check on the mode of travel,
  not on the stride being fitted -- squeezing them would discard the unusual
  gaits the calibration exists to learn.
- **A pinned fit is no longer applied**: `scale()` returns the population
  default while pinned. An earlier version returned the clamped value,
  reasoning that a fit wanting more than the ceiling is better served by the
  ceiling than by 1.0. That holds only if the fit is honest and merely
  clipped. When it is pinned because the input was not walking, the clamped
  value is 3x wrong and the population average is far safer.

Replaying the same session with both changes: peak error 120.8 m -> 82.1 m,
and the fitted stride lands at 1.21-1.53 instead of 2.1-3.0.

### Calibration was measuring GPS noise as turns

Turn-bounded segmentation is what lets the stride be fitted without asking
anyone to walk in a straight line (see above). But the turn was accumulated
as a *running total of absolute per-fix bearing changes*, and GPS course
jitters by a median of 3.4 degrees per fix even when the walker is going
dead straight. That total reaches the 20-degree threshold in under three
fixes -- roughly 4 m -- closing a segment that then fails the 15 m minimum
and is discarded.

On a logged walk: **81 of 82 segments closed on a "turn" while walking
straight, and 79 of 82 were thrown away for being too short.** Median segment
length 5.8 m. It was measuring noise, not turns.

The turn is now the *net* change from the bearing the segment started at,
which is immune to zero-mean jitter and still captures a real turn -- a turn
changes the bearing and keeps it changed. Replayed across three logged walks:

| session | accepted distance, summed | accepted distance, net |
|---|---|---|
| 5 | 36 m | 88 m |
| 6 | 19 m | 133 m |
| 7 | 165 m | 470 m |

That threshold matters twice over, because 100 m of accepted segment
distance is also what makes `calibrated()` true -- and `StrideCalibration`
only persists a scale once it *is* calibrated. So the same bug meant nothing
was ever written to disk, and every session restarted from the population
default. Both symptoms, one cause: calibration taking six minutes within a
session, and never being there at the start of the next one.

(`StrideCalibration.MAX_SCALE` was also still 2.0 after the native ceiling
moved to 3.0, which would have truncated a legitimate fit on the way to disk
and again on the way back.)

### The stride calibration had a runaway

A step whose implied speed exceeds `kMaxPlausiblePdrSpeedMps` is discarded as
a misfire, and the check used to be applied to the *scaled* step length --
the one built from the calibration being fitted. That closes a positive
feedback loop. A rejected step never reaches `addStepSwing`, so its swing is
missing from the fit, while the ground it covered still appears in the GPS
displacement the fit is matched against. The scale inflates, which raises
every subsequent step's implied speed, which rejects more steps.

A logged walk shows it exactly. The fitted scale reached **2.66** and stopped
there -- and 2.78 is precisely the scale at which the 4 m/s ceiling begins
rejecting steps at that walk's measured cadence (0.561 s) and swing
(6.84 m/s^2). It ran away until it hit a wall. A direct least-squares fit on
the same logged data, computing swings offline from the accelerometer and
rotation-vector streams, gives **0.98** -- the population default, essentially
correct.

The cost showed up immediately in the GPS-free stretch: 200 steps at the
runaway scale implied 261 m of walking and produced a 335 m reported path,
against roughly 160 m actually covered.

The check now uses the unscaled Weinberg length, so it still catches a swing
too large to be a footfall but cannot be dragged around by the calibration it
exists to protect.

### Replaying four logged walks against the current filter

`tests/replay_session.cpp` drives the same filter classes over the recorded
CSVs, so every fix in this section is measured against real walking rather
than a signal I invented. "As recorded" is what the device reported live at
the time; "replayed" is the same sensor stream through the filter as it
stands now.

Position error against GPS over the whole session, in metres:

| session | as recorded (med / p90 / max) | replayed (med / p90 / max) |
|---|---|---|
| 30 Jul 15:46 | 1.0 / 3.2 / 9.0 | 0.4 / 1.7 / 4.0 |
| 30 Jul 16:07 | 1.0 / 3.3 / 69.0 | 0.4 / 1.1 / 19.3 |
| 31 Jul 10:25 | 0.6 / 2.5 / 120.8 | 0.5 / 2.3 / 80.4 |
| 31 Jul 12:10 | 0.4 / 1.3 / 18.3 | 0.4 / 1.3 / 15.3 |

The max column is the one that matters: it is the moment of largest error,
which in every case is the end of a GPS-free stretch. Measured there
directly -- drift accumulated when the first fix after the gap arrives:

| session | gap | steps | as recorded | replayed | change |
|---|---|---|---|---|---|
| 30 Jul 16:07 | 154 s | 203 | 69.0 m | 24.7 m | **-64%** |
| 31 Jul 10:25 | 133 s | 202 | 120.1 m | 80.1 m | **-33%** |
| 31 Jul 12:10 | 116 s | 184 | 28.8 m | 24.1 m | **-17%** |

Median error is essentially unchanged, which is expected -- with GPS present
the filter was already tracking to under a metre and there was nothing to
win. Every improvement is in the tail.

Two caveats worth stating. First, the replay orchestration *mirrors*
`SensorEngine` rather than sharing code with it (that loop is bound to the
NDK sensor queue and will not link on a desktop), so these are results about
the filter, not proof about the shipped app. Second, 80 m of drift over a
133-second gap is still 80 m. The changes moved the failure from
catastrophic to merely bad; the section below explains why that ceiling is
where it is.

### What a GPS-free stretch actually costs, measured

The last 75 s of a logged walk had no GPS. In it: 92 steps, so roughly 69 m
of real walking, against 34 m of reported movement -- about half the
distance, before heading error is even counted. Final reported uncertainty
was 5.4 m, which is itself the filter being over-confident about a much
larger error.

Two independent error sources explain it, and both are measured rather than
assumed.

**Distance.** Metres per step over 20-second windows across the walk: mean
0.744 m, standard deviation 0.136 m -- an 18% spread. Cadence does not
explain it either; the same 1.85 Hz cadence produced 1.037, 0.840, 0.670 and
0.507 m/step in different windows. Over 300 m of walking, 18% is +/-54 m
along-track on its own.

**Carry position, which is what drives that spread.** On a walk where the
phone was deliberately turned and swung, the |accel| deviation shifted past
the carry-change ratio in 13 of 15 consecutive 20-second windows, with a 22x
dynamic range end to end. The Weinberg model reads step length from exactly
that quantity, so for a freely-handled phone it has no stable basis. This is
also why carry-change detection now requires the shift to *persist*
(`kCarryChangePersistenceSteps`): resetting on every gesture would leave the
stride permanently unfitted, and PDR permanently deferring to GPS with
nothing calibrated for the gap it exists to cover -- strictly worse than a
slightly stale fit.

Combined with the heading figures below, a hand-carried, freely-moved phone
using IMU alone cannot reach 15 m over minutes without GPS. That is a
property of the sensors and the carry, not of this filter's tuning. What
closes it is changing one of those inputs: fixing the phone's position
(armband, chest strap, pocket) so both the swing model and the device
heading become stable, or a foot-mounted IMU where per-step ZUPT brings
drift to 1-2% of distance travelled, or map matching, or vision.

### The confidence check has to be faster than the failure

A logged walk ended with the reported position heading the opposite way down
the street. Replaying `DeviceHeadingOffset` over that session shows the state
exactly:

| t | GPS course | device yaw | applied heading | error | spread | confident |
|---|---|---|---|---|---|---|
| 477 | 244 deg | -28 deg | -30 deg | 86 deg | 20 deg | yes |
| 484 | 2 deg | -148 deg | -157 deg | **-159 deg** | 31 deg | **yes** |
| 485 | 26 deg | -152 deg | -153 deg | **-180 deg** | 37 deg | **yes** |
| 494 | 44 deg | -139 deg | — | — | 46 deg | no |

The applied heading was 180 degrees wrong while the confidence signal still
read 37 and still said yes. The spread was a symmetric exponential average
with a 20-observation time constant, so it *lagged the corruption it existed
to detect* -- the limit was not crossed until nine seconds and several fixes
after the heading had already reversed. Worse, the last GPS fix landed at
496 s, so the bad offset was then frozen for the whole 82-second tail.

Two changes:

- **Observations taken mid-turn are not learned from**
  (`kMaxCourseChangeForObservationRad`). A GPS course is an average over the
  preceding second while the device yaw is instantaneous; mid-turn their
  difference is mostly the turn, not the carry angle. A turn does not change
  how the phone is held, so there is nothing to learn during one -- skipping
  simply holds the offset fitted on the straight before it.
- **A cluster of large residuals restarts the offset**
  (`kDisagreementWindow`, `kDisagreementsToDiscredit`). Four observations in
  the last five disagreeing by more than 90 degrees is not something ordinary
  carrying produces; it is the carry angle having changed. The offset then
  restarts from the observation that proved it wrong and declines to be acted
  on until it has warmed up again.

Counting runs across mid-turn observations too, since those are exactly when
a walker is likely to shift their grip -- so a grip change *during* a turn
cannot hide in the skipped window.

**The first attempt at this was worse than the bug.** Making the spread a
fast-attack envelope -- one disagreeing observation disqualifies the offset
at once, twenty agreeing ones to earn it back -- looked right and was not.
Ordinary carrying produces a wide residual distribution: measured across the
four logged walks the median residual is 8-17 degrees but the 90th percentile
reaches 55-97, so the envelope fired constantly on routine scatter. It cut
the offset's availability to 38-57% of fixes and made two sessions' GPS-gap
drift dramatically worse than leaving the offset alone entirely (+181% and
+26%). "Detect it sooner" was the right instinct pointed at the wrong signal:
scatter and reversal are different things and need different tests.

Separating them, availability is 88-95% across the four sessions and the
held-out heading error improves on three of them. On the session that
reversed, the estimator disqualifies itself at t=494 with the offset restarted
on the new grip, and the held-out error over the session falls from a median
of 12.7 degrees and p90 of 60 to 10.0 and 32.

The honest cost: four fixes is roughly four seconds, and on that session two
headings around 170 degrees wrong are still applied inside the window before
the cluster completes. A shorter window catches them but starts firing on
noise -- swept at three-in-five and two-in-three, both cost more heading
accuracy across the other sessions than the earlier detection bought back.

### The compass was already there; it was the misalignment that was missing

Android's `TYPE_ROTATION_VECTOR` is a 9-axis fusion including the
magnetometer, so the device yaw this app already consumes *is* a compass
heading, referenced to magnetic north and free of the unbounded drift an
integrated gyro would show. A logged walk confirms it: the mean offset
between device yaw and GPS course was +13 degrees over the first half of the
walk and +12 over the second.

So the compass was never the problem. The problem is that it reports where
the *phone* points, not where its owner walks, and on the same walk that
error decomposes cleanly:

| | |
|---|---|
| device yaw vs GPS course, total | median 14.1 deg, p90 71.3 |
| constant part (how it is held) | +12.7 deg |
| what remains after removing it | median 8.7 deg, p90 62.3 |

`DeviceHeadingOffset` learns that constant part from GPS course whenever the
walker is moving fast enough for course to mean anything, and applies it when
GPS is gone. Replayed over the logged walk predicting each fix *before*
learning from it -- so, held out, the way a gap would experience it:

| heading source | median | p75 | p90 |
|---|---|---|---|
| raw compass (phone yaw) | 14.1 deg | 25.8 | 71.3 |
| **compass + learned offset** | **11.1 deg** | 25.7 | 55.3 |
| gait heading (PCA) | 25.6 deg | 40.5 | 87.7 |

The compass corrected for carry is 2.3x better than the gait-derived heading
this project built for the purpose, and it is available continuously rather
than only when the motion is anisotropic enough to read an axis from. It is
now the preferred source, with the gait heading as fallback. Over a 300 m
GPS-free stretch that is about 58 m of cross-track error at the median,
against roughly 130 m for the gait heading.

The heading's 1-sigma uncertainty now travels with the PDR velocity update.
Across-track velocity error is `speed * sin(heading error)`, which at walking
pace and 10 degrees is comparable to the speed error itself, so a correction
that claimed only the speed uncertainty would have the filter absorbing a
confidently wrong direction.

The remaining limitation is honest and unavoidable: the offset is only
observable while GPS is present. Re-gripping the phone mid-gap invalidates it
with nothing available to notice, which is what the p90 above is made of. The
observed spread is tracked alongside the offset so that confidence is sized
rather than assumed, and a phone handled too freely for one offset to
describe is declined outright.

### Heading is the remaining blocker for GPS-free accuracy

With distance now handled -- the stride fits, and the step detector matches
the platform sensor to within 1% -- heading is what stands between this and
the 15 m target. Measured against GPS course on a real walk:

| source | median error | p90 |
|---|---|---|
| device yaw (where the phone points) | 20.7 deg | 80.1 |
| filter velocity heading | 27.8 deg | 143.1 |

Device yaw is the best of them and still not enough. It is not a sensing
problem -- the platform rotation vector is magnetometer-referenced, so the
absolute direction is sound -- it is that the phone is not pointed along the
direction of travel, and the offset between the two is not constant. Learned
with a 10 s time constant and then used to *predict* (not fit) the next
course, it gives 16.8 deg median, and the offset itself wanders from -4 deg
to +41 deg across the walk. At 16.8 deg, a four-minute GPS-free stretch at
walking pace accumulates roughly 90 m of cross-track error against a 15 m
target.

So the honest position is that none of the three heading sources is good
enough on its own, and the fix is not more tuning of any one of them.

### A stride fit belongs to one carry position

The answer to "does the phone have to stay in the same place" is: for step
detection no, for stride calibration it used to be yes, and now no.

The Weinberg model reads step length from the vertical acceleration swing,
and how much of each footfall reaches the device varies several-fold between
a hand held steady, a swinging arm, a trouser pocket and a bag. Moving the
phone mid-walk therefore invalidates the fitted scale outright, and silently
-- nothing else about the signal changes. The per-step swing factor is
itself the fingerprint of the carry, so `StrideCalibrator` averages it over
`kSwingRegimeSteps` and discards the fit when it shifts. It is discarded
rather than adjusted: there is no way to map a scale from one carry onto
another, and continuing to apply a stale one is the whole failure. PDR then
stands down to GPS until a fresh fit is earned.

Because the swing factor is a fourth root it compresses hard -- a 2.4x
change in raw swing shows up as only 1.25x here. Measured, the detector
fires at about 1.4x on the swing factor (roughly 3.8x in raw swing, which is
the held-in-front to in-hand transition) while tolerating +/-50% step-to-step
variation within one carry. Small carry differences that barely move the fit
are correctly ignored.

The related failure, from the same logged walk: the least-squares fit can
want a scale the clamp will not give. It pinned at 2.0 after 45 s, and
because that still counted as "calibrated", PDR was licensed to argue with
GPS and drove the filter to 14 m/s against a true 1.3 for the next 27 s. A
pinned fit is the model failing for this carry, not a calibration, so it now
reports as uncalibrated -- the clamped scale is still applied, since a fit
asking for more than 2.0 is better served by 2.0 than by 1.0, but PDR yields
to GPS instead of claiming confidence the fit cannot support. The UI says so
distinctly, because unlike "still learning", more walking will not fix it.

### Carry position is a first-class parameter

Testing is done with the phone held out in front and watched while walking,
which is the most damped carry there is -- a hand deliberately stabilising
the device transmits far less of each footfall than a swinging arm or a
trouser pocket. It is easy to treat as an incidental detail. It is not: the
step detector's threshold floor was originally set at 0.35 m/s^2 from raw
sensor noise, overlooking that the smoothing stage already cuts that noise
about six-fold before the threshold sees it, and at that value this carry
detected **zero** steps across three minutes of simulated walking -- the
same total failure the platform sensor produced, from an unrelated cause.

The floor was then swept rather than argued. From 0.35 down to 0.08, ten
minutes of simulated stationary noise produced no false step at any value,
at sensor noise from 0.03 to 0.25 m/s^2; the smoothing, not the floor, is
what rejects a still phone. At 0.18 every carry tested lands within 3.6%:

| carry / gait | error |
|---|---|
| hand, normal walk | +0.3% |
| pocket, damped | +0.7% |
| bag, heavily damped | -0.7% |
| brisk walk | 0.0% |
| slow amble | +0.9% |
| jog | 0.0% |
| held in front, reading | -2.4% |
| held in front, slower | -3.6% |

`filter_state.csv` also records `device_yaw_rad`, where the phone's own +Y
axis points. It is never used as a travel heading, and for a pocketed phone
it would be meaningless. But for this carry the device points roughly where
its owner is walking, which would make it the strongest heading signal
available -- and the gait-PCA heading has a specific reason to struggle
here, since a stabilised phone may see more side-to-side body sway than
fore-aft acceleration, in which case PCA recovers an axis perpendicular to
travel. Logging both against GPS course is what will settle it.

- **Step-based pedestrian dead reckoning (PDR)**: ZUPT covers being
  stopped; this covers the opposite case, actually walking/running without
  GPS, where unaided double-integration has *unbounded* speed/position
  error. Each detected step triggers a Weinberg (2002)
  step-length estimate -- `stepLength = K * (aMax - aMin)^(1/4)`, from the
  min/max vertical world-frame acceleration seen since the previous step
  (`pdr_utils.cpp`, unit-tested standalone) -- divided by the step interval
  to get an implied walking speed, applied as a Kalman velocity
  pseudo-measurement. PDR supplies the *magnitude*; the direction it's
  applied along comes from `HeadingEstimator` (see "Gait-derived travel
  heading" below), so the correction is built entirely from evidence
  independent of the drifting velocity estimate it's correcting.
  This turns the unbounded quadratic-in-time error of pure double
  integration into something closer to linear-in-distance-walked. The
  population-average step-length constant (`kWeinbergStepLengthConstant =
  0.5`) is fitted to the actual user's stride from ordinary walking -- see
  "Keeping the stride calibrated" below, which is where most of the
  GPS-free accuracy actually comes from.
- **PDR stands down while GPS is healthy**: PDR exists to bound drift
  *through a gap*, not to compete with a working fix, so its velocity
  correction is suppressed while an accurate GPS position fix has been
  accepted within the last 5 seconds. This matters much more than it sounds:
  PDR fires at ~2 Hz, ungated, against GPS position updates at ~1 Hz, so a
  miscalibrated stride or a skewed gait heading gets asserted twice as often
  as GPS gets to correct it. Measured against this filter (GPS at 1 Hz / 5 m
  accuracy, walking):

  | Scenario | RMS position error |
  |---|---|
  | GPS position only | 1.0 m |
  | + PDR, perfectly calibrated | 0.5 m |
  | + PDR, stride 15% off | 6.1 m |
  | + PDR, stride 30% off | 14.7 m |
  | + PDR, gait heading 30° off | 123.6 m |

  GPS speed/bearing updates do not rescue it. Whether to defer therefore
  turns on how trustworthy PDR is, not on GPS being pristine: an
  **uncalibrated** PDR always yields while GPS is present, and a calibrated
  one is allowed to help (it genuinely does -- 1.0 m to 0.5 m above). With
  suppression, every degraded row above collapses back to the GPS-only
  figure.

  The bar for "GPS is present" is deliberately generous (40 m). An earlier
  15 m bar was far too strict -- real phone GPS routinely reports 15-25 m in
  a pocket, near buildings, or under cover, so suppression never engaged in
  ordinary use and uncalibrated PDR fought GPS the whole time. That presents
  specifically as position drifting off *once walking starts*, while standing
  still looks fine, since PDR only fires on steps. Steps still accumulate toward stride
  calibration while suppressed, which is the whole mechanism by which PDR
  becomes trustworthy for the gap it exists to cover.

  During an actual gap PDR remains enormously valuable, and its accuracy is
  dominated by stride calibration rather than by any tuning constant --
  after 240 s without GPS (336 m walked): 124.7 m error with no PDR, 2.2 m
  with a calibrated stride, 104 m with a 30%-off stride. Advertising wider
  uncertainty while uncalibrated (`kPdrSpeedRelativeStdDevUncalibrated`) is
  honest but does very little on its own -- a systematic error applied
  hundreds of times converges to itself almost regardless of the covariance
  claimed for it. **Getting the stride calibrated is the single highest-value
  thing for GPS-free accuracy** -- see "Keeping the stride calibrated" below.
- **PDR implied-speed plausibility ceiling**: `pdr_utils.cpp`'s clamp
  bounds step *length* (0.2-2.0m), but that alone doesn't bound implied
  *speed* -- the 2.0m ceiling divided by the shortest accepted step
  interval (`kMinStepIntervalSeconds`, 0.2s) still implies 10 m/s, which a
  single spurious/double-triggered step detection (or a momentarily
  corrupted acceleration-swing window, e.g. right at a stationary-to-moving
  transition) can reach even though no real pedestrian pace does. Since
  PDR's velocity update is deliberately ungated (see below), an implausible
  implied speed would otherwise apply unconditionally and get integrated by
  every subsequent `predict()` call -- visible as the position jumping,
  the same symptom an ungated GPS outlier causes, but reachable with GPS
  off entirely. `SensorEngine` checks implied speed against a hard 4.0 m/s
  ceiling (`kMaxPlausiblePdrSpeedMps`) before applying it, and skips the
  whole step (both the velocity update and the step-length calibration
  accumulation) if it's exceeded, logging the rejection.
- **Gait-derived travel heading**: PDR sets the *magnitude* of horizontal
  velocity, but something has to supply its *direction*. Originally that was
  the filter's own velocity vector (PDR rescaled it in place, preserving
  direction) -- which during a GPS gap is a positive feedback loop: whatever
  heading error the velocity has drifted into gets reasserted, confidently
  and at full walking speed, on every single step. `HeadingEstimator`
  (`heading_estimator.cpp`) breaks that loop by deriving direction from an
  independent signal: a sliding-window PCA over *world-frame* horizontal
  acceleration, whose dominant axis aligns with the direction of travel
  (a walking body accelerates and decelerates fore-aft far more than
  laterally). Running the PCA in world frame -- the samples are rotated
  through the attitude estimate before they arrive -- means device pose
  never enters the result, so the estimate survives the phone being
  pocketed, rotated, or carried at an angle, which is what rules out simply
  using the device's own forward axis. Heading accuracy then rests on the
  attitude estimate's yaw (compass / platform rotation vector) rather than
  on accumulated velocity drift.

  PCA recovers an axis, not a direction, so the 180-degree ambiguity is
  resolved from GPS course-over-ground when available
  (`observeReferenceCourse`, same speed gate as the yaw recalibration) or
  from continuity with the previously resolved heading; until one of those
  exists the estimator reports nothing rather than risk being exactly
  backwards, and PDR falls back to the (rescale-capped) velocity-direction
  path. Known limits, all covered by tests: it needs a few steps of history
  so sharp turns lag slightly, it produces nothing while standing still
  since there's no gait to read, and it assumes body motion equals travel,
  so an escalator or vehicle carrying a still walker isn't described.
- **PDR velocity-rescale ceiling**: separately from the implied-speed
  ceiling above, the *ratio* by which one step may rescale the current
  velocity is capped (`kMaxPdrVelocityRescaleFactor`). PDR keeps the
  existing velocity's direction and rescales its magnitude, so if the
  filter's speed estimate has sagged to just above the 0.2 m/s
  direction-trust floor, an ordinary ~1.4 m/s walking step implies a ~7x
  rescale -- taking the direction of a near-stationary estimate (numerical
  noise at that magnitude, not a real bearing), amplifying it to full
  walking speed, and asserting it confidently. That produces a large
  positional excursion in an arbitrary direction: a *jump*, not drift, and
  it's reachable with GPS off entirely. The implied-speed ceiling does not
  catch this, since the implied speed itself is perfectly ordinary -- it's
  the ratio against a collapsed estimate that explodes. Capping the rescale
  lets a genuinely-too-slow estimate still converge upward over a few steps
  (well under a second at walking cadence) instead of in one violent
  correction.
- **Barometer (where present)**: pressure readings give a precise *relative*
  altitude -- a decent MEMS barometer resolves well under a meter of change
  -- but their absolute value drifts with local weather (a passing pressure
  system can shift it tens of meters), so it's only used once anchored: the
  first time a GPS fix with good vertical accuracy (< 15m) arrives while a
  barometer reading exists, `SensorEngine::onGpsFix` records the offset
  between the two, and every subsequent barometer sample becomes an Up-axis
  Kalman update via that offset. Every later good-accuracy GPS fix
  re-anchors the offset, keeping the weather drift bounded. This is what
  lets altitude stay accurate indoors/underground during a GPS gap, well
  past what IMU-only vertical dead reckoning could hold. Devices without a
  barometer (common on budget phones) fall back to GPS/IMU-only altitude, as
  before; `PositionUpdate.baroActive` tells a consumer which is in effect.
- **GPS-bearing yaw recalibration**: none of the above corrects *heading*,
  only speed/altitude -- so `SensorEngine::onGpsFix` also compares GPS
  course-over-ground to the Kalman filter's own dead-reckoned heading
  whenever both are moving fast enough to be meaningful (GPS speed >= 1
  m/s, current speed >= 0.2 m/s), and nudges the attitude estimate's yaw
  (`AttitudeEstimator::rotateYaw`, 30% of the discrepancy per fix) toward
  it. GPS course-over-ground is magnetometer-free *and* misalignment-free
  -- it reflects actual direction of travel regardless of any magnetic
  interference or however the phone happens to be oriented on the body --
  so this fixes both the "uncalibrated magnetometer" limitation and the
  "device orientation isn't direction of travel" problem PDR deliberately
  didn't try to solve, at least during the fraction of time GPS is
  actually available.
- **Hard-iron magnetometer calibration**: GPS-bearing recalibration only
  runs while GPS is available, so it can't touch a heading bias that
  develops or persists *during* a gap. `MagnetometerCalibrator`
  (complementary-filter mode only) attacks the dominant fixable piece of
  that directly: every phone has some fixed magnetic offset of its own
  (speaker magnet, camera actuator), which -- unlike an acute disturbance
  -- is stable enough to still look like a plausible Earth field in
  magnitude while pointing the wrong way. It tracks the running min/max of
  each raw magnetometer axis as the phone naturally rotates through
  different orientations during use, estimates the bias as the midpoint of
  that range per axis, and subtracts it before readings reach
  `AttitudeEstimator::correct()`. Opportunistic, not a blocking calibration
  step -- it converges gradually and only if the phone actually rotates
  through some variety of orientations; held perfectly still, the estimate
  just stays near zero (safe, not useful). It doesn't touch environmental
  disturbances (a building's steel frame) or soft-iron distortion (would
  need a full ellipsoid fit) -- only the device's own offset.
- **Gyroscope bias estimation (ZARU)**: the same root-cause idea as
  accelerometer bias, applied to heading specifically. While the device is
  confirmed stationary (reusing the accelerometer-magnitude quiescence
  detector ZUPT already computes -- and, unlike ZUPT, running from app
  start rather than waiting on the first GPS fix, since it doesn't touch
  the Kalman filter at all), true angular velocity is known to be zero, so
  any nonzero gyroscope reading in that window *is* bias.
  `AttitudeEstimator::updateGyroBias` blends it into a running estimate,
  subtracted from every future integration. This matters most precisely
  when the accel+mag correction is itself untrustworthy -- a sustained
  environmental disturbance that still passes the magnitude gate, or a
  long indoor stretch before hard-iron calibration has converged -- since
  gyro bias would otherwise be the one remaining unchecked heading drift
  source in exactly that situation.

Attitude (`attitude_estimator.cpp`) is, by default, a direction-cosine-matrix
complementary filter: the gyroscope is integrated for fast response,
continuously nudged back toward the absolute orientation implied by gravity
(roll/pitch) and the magnetic field (yaw), so it doesn't drift like pure
gyro integration would. `correct()` also rejects the magnetometer reading
outright (coasting on gyro alone for that sample) when its magnitude falls
outside Earth's plausible field range (~15-90 uT, deliberately wider than
the true ~25-65 uT range to admit an uncalibrated baseline shift) -- a
cheap guard against acute local interference (a speaker magnet, a steel
desk, an elevator) contaminating the heading estimate, distinct from and
complementary to the hard-iron calibration above (which handles the
device's own *persistent* offset, not momentary disturbances).

### Attitude source: this app's filter, or the phone's own AHRS

Android's sensor stack already computes an AHRS-quality attitude estimate --
`TYPE_ROTATION_VECTOR` -- with proper magnetometer calibration and gyro bias
estimation, usually tuned per-device by the OEM. `SensorEngine` can use
either that or its own hand-rolled complementary filter, chosen per session
via `SensorEngine::start`'s `attitudeSource` argument:

- `AttitudeSource::kComplementaryFilter`: this repo's own DCM filter,
  described above. Fully transparent and independently unit-tested, but its
  magnetometer hard-iron calibration and gyro bias estimation both need the
  device to actually rotate through varied orientations during the session
  to converge -- a phone held steady the whole time never gives it that, so
  yaw can stay wrong for the entire session. See "Known limitations" below.
- `AttitudeSource::kPlatformRotationVector` (default): consumes
  `ASENSOR_TYPE_ROTATION_VECTOR` directly (still via the NDK, so this stays
  off the Java/Dalvik path same as everything else here). Generally more
  accurate since its calibration persists across the phone's whole usage
  history rather than needing to reconverge each session, at the cost of
  being a per-OEM black box. Falls back to the complementary filter
  automatically, with a log warning, if a device has no rotation vector
  sensor.

From Kotlin, this is `NativeEngine.AttitudeSource.COMPLEMENTARY_FILTER` or
`.PLATFORM_ROTATION_VECTOR`. Two ways to select it:

```kotlin
// Per-session, via the service start Intent:
val intent = Intent(context, DeadReckoningService::class.java)
    .putExtra(DeadReckoningService.EXTRA_ATTITUDE_SOURCE, NativeEngine.AttitudeSource.PLATFORM_ROTATION_VECTOR.nativeValue)
ContextCompat.startForegroundService(context, intent)
```

```kotlin
// Or change the app-wide default in DeadReckoningService.kt:
private val DEFAULT_ATTITUDE_SOURCE = NativeEngine.AttitudeSource.PLATFORM_ROTATION_VECTOR
```

Only takes effect the next time the service starts from stopped; a session
already running keeps whatever source it started with. There's no UI toggle
for this yet -- it's a code-level choice only.

### Starting without a live GPS fix

`LocationBridge` seeds the filter from the platform's cached last-known
location (checking GPS and network providers) if one exists and is younger
than 15 minutes, rather than always blocking on a fresh live fix. Since a
cached fix might be stale, its position uncertainty is inflated by how far
the device could plausibly have moved since (assuming up to ~12 m/s, a brisk
run/cycling pace) -- so if it's wrong, the first live GPS fix (or ordinary
Kalman convergence once moving) corrects it quickly rather than the filter
overtrusting a stale guess. There's still no way to start entirely offline
with zero location history: some prior fix (live or cached) is required.

### GNSS acquisition status

Nothing arrives from Android's location stack until GPS actually locks, so a
cold start -- which can legitimately run for minutes with no almanac, indoors,
or under cover -- is otherwise indistinguishable from a hang or a failure.
`LocationBridge` therefore also subscribes to `GnssStatus` callbacks, which
*do* arrive continuously while acquiring, and surfaces them on `PositionUpdate`:

- `satellitesVisible` / `satellitesUsedInFix` -- the second is the number
  worth watching while waiting, since roughly four are needed before a fix is
  possible at all; seeing it climb means progress rather than a stall.
- `fixCount` and `secondsSinceLastFix` -- whether live fixes are arriving,
  and how stale the newest one is.
- `timeToFirstFixSeconds` -- time to first fix as the GNSS engine itself
  reported it.
- `gpsProviderEnabled` -- false when Location is switched off in system
  settings, which otherwise presents exactly like a receiver still acquiring
  (an easy confusion when the toggle is being used deliberately to test
  GPS-free behaviour).

Both the main screen and the map screen render these as a status line, so the
wait for a first fix is visible rather than silent. Note that a
last-known-location seed does not count as a fix here: the filter may report
a valid position from a cached seed while `fixCount` is still 0, which is
accurate -- no live fix has arrived yet.

### Detecting dropped sensor events

`SensorEngine`'s read loop drains its `ASensorEventQueue` fully on every
wake, so it never leaves available events unread -- but the NDK exposes no
counter for events the HAL/kernel itself discarded before delivery (e.g. if
this thread were ever starved long enough for the queue to fill). As a
proxy, it compares each gyro/accelerometer sample's *hardware* timestamp
gap against the interval actually requested via
`ASensorEventQueue_setEventRate`: a gap more than 3x that interval means
samples went missing upstream (a processing delay alone wouldn't produce
this, since a delayed-but-not-dropped batch is still drained with its
original, closely-spaced timestamps). A gap large enough to trip
`kMaxPlausibleDtSeconds` (0.5s) is logged too, distinctly, since that
interval's contribution to the filter is discarded outright rather than
integrated. Both warnings go to logcat under tag `AndroidFilter`, rate-limited
to once per second so sustained scheduling pressure doesn't turn the logging
itself into a performance problem.

**Known limitations**, worth knowing before relying on this for anything
serious: the lat/lon-to-local-meters conversion (`geo_utils.cpp`) uses a
flat-earth approximation good for the few-kilometer spans typical of a
walk/run, not long-range navigation; with `kComplementaryFilter` (not the
default, but still available), hard-iron calibration only corrects the
device's own fixed magnetic offset, not soft-iron distortion or
environmental/external disturbances (a building's steel frame -- gyro bias
estimation helps here too, but only to the extent the gyro's own bias, not
the magnetometer's wrong-but-plausible reading, is the limiting factor), and
only converges at all if the phone rotates through some variety of
orientations during the session (this is specifically what
`kPlatformRotationVector`, the default, generally handles better, see
above); GPS-bearing yaw recalibration only runs while
GPS is actually available and moving fast enough (>= 1 m/s) for
course-over-ground to be meaningful, so it can't help *during* a GPS gap,
only leave heading better-calibrated going into one; the accelerometer- and
gyroscope-bias process-noise/initial-uncertainty constants
(`kAccelBiasRandomWalkStdDev`, `kInitialAccelBiasStdDev`,
`kGyroBiasCorrectionGain`) are reasonable-default estimates, not measured
against real phone-grade IMUs; and indoors/without GPS, position accuracy
while actually moving rests on PDR's step-length model and whatever bias/
heading calibration was last achieved -- ZUPT (stopped) and PDR
(walking/running) between them bound *speed* fairly well through a gap, and
accelerometer bias estimation shrinks the error those corrections are
fighting in the first place, but a heading bias from an environmental
disturbance that develops or persists entirely within a single GPS-less
stretch (e.g. walking indoors from the start) will still steer the
dead-reckoned path consistently wrong even though its pace stays about
right.

## Running persistently, across reboots

Tracking is meant to behave like an always-on system service rather than
something tied to `MainActivity` being open. `MainActivity.onCreate` starts
it on every fresh launch (binding to the already-running service if
`BootReceiver` got there first, so the UI reflects reality either way), and
`BootReceiver` (`BootReceiver.kt`) restarts `DeadReckoningService` on
`BOOT_COMPLETED` -- and on `MY_PACKAGE_REPLACED`, so an app update doesn't
silently leave tracking off -- without `MainActivity` ever being opened.
`TrackingPreferences` (`TrackingPreferences.kt`) persists the on/off flag
that `BootReceiver` consults, written whenever the user taps Start/Stop.

Startup and reboot are deliberately separate questions. **Opening the app
always starts tracking**, unconditionally -- it does not consult the flag,
because gating startup on it meant a single Stop press persisted across every
later launch and left the app parked on "Not tracking". The flag's only job
is telling `BootReceiver` whether to bring tracking up after a reboot, so an
explicit Stop still survives a restart of the device; it defaults to on, so a
device that reboots before the app has ever been opened still comes up
tracking. Stop therefore stops tracking now and keeps it stopped across a
reboot, but reopening the app starts it again.

Only location permission gates any of this. `POST_NOTIFICATIONS` is
requested alongside it but never blocks tracking -- denying it only hides the
foreground-service notification. (An earlier version decided success by
looking up `ACCESS_FINE_LOCATION` in the permission-result map; since only
*missing* permissions are requested, a device with location already granted
and notifications not returned no entry for location, which read as a denial
and silently prevented tracking from ever starting.) If location permission
has been revoked, `BootReceiver` silently does nothing -- a background
receiver has no UI to re-request a permission from -- so opening the app is
what recovers it, and the screen says so explicitly rather than appearing
stuck. Pair this with the battery-optimization exemption above for the
closest this app gets to genuine "runs unattended in the background
indefinitely" behavior without root: it's still an ordinary app process
(subject to the OS killing it under memory pressure, `START_STICKY`
restarting it, and so on), not a real system service registered with
`protectionLevel="signature|privileged"` -- that requires either the
platform signing key or root access to self-grant it, and is a separate,
deliberately deferred path from this one.

## Using it from another app

`DeadReckoningService` is exported and pushes live updates to any bound
client over AIDL -- this app's own `MainActivity` included, which
deliberately consumes the service the same way an external app would rather
than taking an in-process shortcut.

1. Declare the permission and (on Android 11+) visibility in your app's manifest:

   ```xml
   <uses-permission android:name="com.androidfilter.app.permission.BIND_POSITION_SERVICE" />
   <queries>
       <package android:name="com.androidfilter.app" />
   </queries>
   ```

2. Copy the three files under `app/src/main/aidl/com/androidfilter/app/`
   (`IDeadReckoningService.aidl`, `IPositionUpdateListener.aidl`,
   `PositionUpdate.aidl`) into the same package path in your own app, and
   enable `buildFeatures { aidl = true }`.

3. Bind and register a listener:

   ```kotlin
   val intent = Intent("com.androidfilter.app.action.BIND_DEAD_RECKONING")
       .setPackage("com.androidfilter.app")
   bindService(intent, object : ServiceConnection {
       override fun onServiceConnected(name: ComponentName?, binder: IBinder?) {
           val service = IDeadReckoningService.Stub.asInterface(binder)
           service.registerListener(object : IPositionUpdateListener.Stub() {
               override fun onPositionUpdate(update: PositionUpdate) {
                   // update.eastMeters / northMeters / upMeters / velocity*Mps
                   // arrive at ~13 Hz (DeadReckoningService.PUSH_INTERVAL_MS),
                   // smooth enough for a walking/running pace or route display.
               }
           })
       }
       override fun onServiceDisconnected(name: ComponentName?) {}
   }, Context.BIND_AUTO_CREATE)
   ```

   Or call `service.getLastPosition()` for a one-off pull instead of
   registering a listener.

`PositionUpdate.eastMeters`/`northMeters`/`upMeters` are relative to an
arbitrary per-session origin (wherever the tracked device's first GPS fix
landed) -- use `originLatitudeDeg`/`originLongitudeDeg`/`originAltitudeMeters`
(also on `PositionUpdate`) if you need to convert back to absolute
coordinates. `PositionUpdate` also carries `currentLatitudeDeg`/
`currentLongitudeDeg` directly, so consumers that just want a point to plot
(a map, a location provider) don't have to redo that conversion: these are
computed natively (`geo_utils::toGeodetic`, the algebraic inverse of the
`toLocalEnu` conversion used to establish the origin) from the origin plus
the current local ENU offset, and are only meaningful when `originValid` is
true.

### GPS-authoritative reporting

While GPS fixes are arriving, the *reported* position is driven onto them
rather than onto the filter's own prediction. A fused estimate only beats raw
GPS while the inertial side is trustworthy; when it isn't, fusion pulls a
perfectly good fix away from the truth, and the more confident the filter is
in itself the harder it pulls. Making GPS authoritative means "GPS available"
is a case the output can be trusted in without first having to be right about
the IMU.

It is applied as an offset on the reported position only
(`reportOffset_`), eased toward each accepted fix at
`kGpsAuthorityBlendGain`. Two consequences matter:

- **The internal filter state keeps fusing normally.** That matters because
  the stride calibrator consumes the fused estimate, whose endpoint error is
  ~1-2 m against a raw fix's ~5 m, and calibration accuracy scales as
  `sigma / sqrt(segmentLength * totalDistance)`. Letting GPS-authoritative
  reporting leak into calibration would roughly triple that noise and need
  2-3x more walking for the same stride confidence. PDR therefore keeps
  learning from GPS at full quality even while its own corrections are
  standing down.
- **The handoff is continuous in both directions.** When fixes stop the
  offset simply freezes, so dead reckoning continues from the last
  GPS-anchored position rather than jumping to wherever the filter's internal
  estimate had drifted. Measured discontinuity at the transition: 0.014 m.

This is deliberately **insurance rather than accuracy**. In simulation, with
a well-behaved inertial path, pure fusion is better (1.79 m mean error vs
~2.4 m for GPS-authoritative, both against 5 m fixes). What it buys is a
bound: the reported position cannot wander away from GPS on the strength of a
bad inertial prediction. Velocity is deliberately left as the filtered
estimate -- it is what ZUPT acts on, and GPS reports no usable bearing at
walking speeds near zero.

### Keeping the stride calibrated

Because stride calibration dominates GPS-free error, it has to happen from
ordinary walking rather than from anything the user is asked to do specially.

The difficulty is that the GPS side of the comparison is a straight-line
displacement while the PDR side is an accumulated path length, so a route that
turns compares two different quantities and biases the fitted stride
*downwards* -- an L-shaped 50 m + 50 m walk covers 100 m of path but only 71 m
of displacement, understating stride by 29%. Demanding a long straight walk to
dodge that is not a reasonable requirement.

So `StrideCalibrator` (`stride_calibrator.cpp`) lets **turns define the
segments** instead of disqualifying them. A segment ends when the direction of
travel has swung past ~20°, which makes every segment straight by construction
and its displacement a valid stand-in for its path length. Walking down a
corridor, round a corner, and down the next produces usable segments on its
own. Segments are combined by least squares through the origin rather than
applied individually, so a segment only has to carry signal -- not be accurate
alone -- and the estimate keeps sharpening with any further walking.

Accuracy scales as roughly `sigma / sqrt(segmentLength * totalDistance)`, so
the calibrator is fed the *filtered* position rather than raw fixes: a metre or
two of endpoint error instead of five is a direct multiplier on how much
walking is needed. That isn't circular, because PDR stands down whenever GPS
is healthy -- during exactly the periods that produce segments, the filtered
track is GPS-driven. Measured against simulated routes with 90° corners, this
recovers a true stride scale to within a few percent over 200-400 m of
ordinary walking, including on 25 m legs that turn more often than they run.

The fitted scale is persisted (`StrideCalibration.kt`): `DeadReckoningService`
seeds it into the engine before any stepping happens and saves it every 30 s
as well as at shutdown, since a foreground service is routinely killed outright
without `onDestroy` running. Without persistence every restart re-paid the
uncalibrated penalty in full regardless of how much walking had already been
done. A restored scale is weighted as though it had been earned over the
confidence threshold's worth of walking, so later segments refine it rather
than the first short one yanking it around, and only genuinely calibrated
values are written back.

The main screen shows the state (`stride: calibrated (x1.08)` or
`stride: learning`), so it's visible before a GPS-free test whether PDR is
ready for one.

### Data logging for offline analysis

Most of the constants in `sensor_engine.cpp` are documented estimates rather
than values measured against real hardware, and the failure modes that matter
(heading error, stride miscalibration, outlier-gate behaviour) are close to
invisible from a drawn track alone. `LoggingActivity` (MainActivity's "Data
Logging" button) records the underlying data to CSV so it can be analyzed and
the constants tuned against evidence.

Pick any subset of streams; each is written to its own CSV, with a header row
and a fixed schema, inside a per-session timestamped directory:

| Stream | File | Notes |
|---|---|---|
| Accelerometer | `accelerometer.csv` | Raw body frame, gravity included, bias not removed -- exactly what `predict()` is fed |
| Gyroscope | `gyroscope.csv` | Raw, before bias subtraction |
| Magnetometer | `magnetometer.csv` | Uncalibrated, so hard-iron offsets can be re-derived offline |
| Rotation vector | `rotation_vector.csv` | Platform fusion quaternion (x, y, z, w) |
| Pressure | `pressure.csv` | hPa |
| Step events | `step_detector.csv` | Timestamp plus `source`: `accel` (drives PDR) or `platform` (comparison only) |
| GPS fixes | `gps_fix.csv` | Including whether the outlier gate accepted each fix |
| Filter state | `filter_state.csv` | Position/velocity/bias, computed lat/lon, gait vs velocity vs device heading, stride scale, stationary flag |

All timestamps are `CLOCK_BOOTTIME` nanoseconds -- the same clock Android
stamps sensor events with, and the one `SensorEngine` integrates against --
so the files are directly joinable on time, and gaps in them correspond
exactly to gaps the filter saw. Absent optional values (a fix with no
bearing, a heading not yet resolved) are written as empty fields so they load
as NaN rather than as a fabricated zero.

Two columns exist specifically for the open tuning questions:
`gps_fix.accepted_by_gate` makes the outlier gate's decisions visible (a gate
that is too tight or too loose is invisible from the resulting track), and
`filter_state` carries `gait_heading_rad` alongside `velocity_heading_rad`
so the two can be differenced -- their disagreement is the heading error that
used to feed back into PDR.

Sessions land in the app's external files dir, so no storage permission is
involved and `adb` can retrieve them directly:

```sh
adb shell ls /sdcard/Android/data/com.androidfilter.app/files/logs
adb pull /sdcard/Android/data/com.androidfilter.app/files/logs/session_20260729_141530 .
```

That directory is real but not *browsable*: `Android/data/<pkg>/files` is
hidden from ordinary file manager apps under scoped storage (Android 11+),
so a session can exist and still be impossible to find by tapping around a
Files app. `LoggingActivity`'s "Share Last Session" button sidesteps this
rather than requiring `adb`: it zips the most recently created session
(`LogArchiver.kt`) and hands it to Android's share sheet as a `content://`
Uri via a `FileProvider`, so it can go straight to email, Drive, or anywhere
else without the user ever needing to locate the underlying files. The most
recent session is found by scanning the logs directory rather than
remembering it in memory, so it still works if the activity was recreated or
the process died between recording and sharing. Disabled while a session is
actively recording, since the "most recent" directory would otherwise be the
one still being written.

Logging never blocks the sensor thread, which would defeat the point of the
whole native design: producers only format a row and append it to an
in-memory buffer under a short-lived lock, and a dedicated writer thread
swaps those buffers out and performs the file I/O outside it (see
`data_logger.h`). Recording nothing is the default, and the filter has to be
running before a session can start, since the engine that owns the sensor
stream is what does the recording.

### Testing on a map

For bring-up/field testing without a rooted device or a real system
location-provider integration, `MapActivity` (launched from MainActivity's
"View on Map" button) binds to `DeadReckoningService` the same way any
external client would and plots `currentLatitudeDeg`/`currentLongitudeDeg`
as a marker on a live OSMDroid map, with the raw coordinates and current
position uncertainty overlaid as text. It uses OSMDroid (OpenStreetMap
tiles over plain HTTPS) rather than the Google Maps SDK specifically to
avoid an API key and a Play Services dependency, consistent with this
project's avoidance of `FusedLocationProviderClient` elsewhere -- the only
new manifest permission it needs is `INTERNET`, for tile downloads. This
view is for visual sanity-checking (walk around with the phone and watch
the marker track your actual route) rather than a step toward the
system-location-provider or rooted paths discussed above.

`BIND_POSITION_SERVICE` is `protectionLevel="normal"`, so any app can declare
it and be granted it automatically at install time -- there's no runtime
permission prompt gating who can bind.

## Building

Requires Android Studio (or the Android SDK + NDK + CMake command-line
tools) -- this repo was built and its native math tested in a sandbox with
no Android SDK available, so the Gradle/CMake/NDK build itself has not been
run end-to-end. What *has* been verified:

- `app/src/main/cpp/{kalman_filter,attitude_estimator,geo_utils,pdr_utils,magnetometer_calibrator}.{h,cpp}`
  (the Android-independent math core) compile cleanly and pass the tests in
  `app/src/main/cpp/tests/` with a plain desktop C++17 compiler.
- `sensor_engine.cpp`, `jni_bridge.cpp`, and `realtime_thread.cpp` (the
  NDK/JNI-dependent glue) were syntax-checked against stub headers matching
  the real NDK API signatures, since no NDK was available to compile against
  directly.

To build for real:

```sh
git clone <this repo>
cd androidfilter
./gradlew assembleDebug   # or open in Android Studio and hit Run
```

`gradlew` will download Gradle 8.7 and (via the Android Gradle Plugin) the
NDK/CMake toolchain on first run, so it needs network access and the Android
SDK's license accepted (Android Studio handles both automatically).

`app/build.gradle.kts` pins `ndkVersion = "27.0.12077973"` (NDK r27) for the
16 KB memory page size compatibility Android 15+ requires of native
libraries -- if Android Studio doesn't have that exact version, install it
via SDK Manager > SDK Tools > "Show Package Details" > NDK (Side by side),
or bump the pinned string to whatever r27+ version you have. `CMakeLists.txt`
also passes `-Wl,-z,max-page-size=16384` explicitly to `androidfilter`'s
linker as a belt-and-suspenders, independent of the NDK's default.

To re-check the native filter math in isolation after changing it, without a
full Android build:

```sh
cd app/src/main/cpp
g++ -std=c++17 -O2 -Wall -Wextra \
  tests/kalman_core_test.cpp kalman_filter.cpp attitude_estimator.cpp geo_utils.cpp pdr_utils.cpp \
  magnetometer_calibrator.cpp heading_estimator.cpp data_logger.cpp \
  stride_calibrator.cpp \
  -pthread -o /tmp/kalman_core_test
/tmp/kalman_core_test
```

## Project layout

```
app/src/main/cpp/
  linear_algebra.h        small Vector3/Matrix3/Vector9/Matrix9 math, header-only
  kalman_filter.{h,cpp}   9-state position/velocity/accelerometer-bias filter
  attitude_estimator.{h,cpp}  gyro+accel+mag complementary filter (DCM-based), gyro bias
  geo_utils.{h,cpp}       lat/lon <-> local ENU meters, barometric pressure <-> altitude
  pdr_utils.{h,cpp}       Weinberg step-length model for step-based dead reckoning
  magnetometer_calibrator.{h,cpp}  opportunistic hard-iron magnetometer calibration
  heading_estimator.{h,cpp}  gait-derived direction of travel (PCA on horizontal accel)
  data_logger.{h,cpp}     CSV recording of sensor/filter streams, off the sensor thread
  stride_calibrator.{h,cpp}  fits per-user stride from turn-bounded GPS segments
  realtime_thread.{h,cpp} best-effort thread priority elevation
  sensor_engine.{h,cpp}   NDK sensor read loop, owns the filter + attitude estimator
  jni_bridge.cpp          JNI entry points called from NativeEngine.kt
  tests/                  standalone (non-Android) sanity tests for the math core

app/src/main/java/com/androidfilter/app/
  NativeEngine.kt             JNI facade
  LocationBridge.kt           wraps LocationManager, feeds GPS fixes to native code
  DeadReckoningService.kt     foreground service; owns the native engine; AIDL server
  BootReceiver.kt             restarts tracking after reboot/update if it was left on
  TrackingPreferences.kt      persists the user's on/off intent for BootReceiver
  StrideCalibration.kt        persists the GPS-fitted stride scale across sessions
  MainActivity.kt             demo UI; binds to the service like any external client would
  MapActivity.kt              OSMDroid test map; plots live lat/lon from the service
  GnssStatusText.kt           formats GNSS acquisition status for the UI
  LoggingActivity.kt          stream selection + start/stop for CSV data logging
  LoggingPreferences.kt       persists the selected log streams
  LogArchiver.kt              zips a session directory for the share-sheet button
  PositionUpdate.kt           Parcelable filter snapshot, shared across the AIDL boundary

app/src/main/aidl/com/androidfilter/app/
  IDeadReckoningService.aidl, IPositionUpdateListener.aidl, PositionUpdate.aidl
```
