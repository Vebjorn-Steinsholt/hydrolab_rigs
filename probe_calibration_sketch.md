# Sketch: `probe_calibration`, WP1's static calibration from a catman record (TODO 72)

A laptop tool that takes a calibration record from catman (`.bin`, read with `catman_bin`) and
the heights it was held at, finds the still steps, and gives the slope, the residuals, the
curvature and the zero's drift. It replaces reading 13 values off the screen and fitting them by
hand, and it shows the curve that misled 2026-12-04.

**Status (2026-12-07):** coded, tests and docs done, *Check* passes on the laptop; today's
`wp1_cal.bin` remains (TODO 72). A step's reading changed from median to mean (decision 3), and the
procedure is the lab's (decision 1: lowered hole by hole, back to the middle). The tool below
was run again on the two calibration records of 2026-12-04 from the stick (`cAL_probe412.bin`,
`check_probe412.bin`, copied to `~/wave_sessions/2026-12-04_check5`): see *Check*. Written
against `wave-probe` at `fb9d8e1`.

## Problem

2026-12-04 ([rig_test_2026-12-04.md](rig_test_2026-12-04.md), *WP1*): WP1 is curved. Over
13 cm its slope rises from 0.0227 to 0.0241 m/V (±0.6 mm about a straight line). A ±2 cm check
at one height gave 0.0242, the 13-point fit 0.0234, and the plays ran at a third height where
the slope is about 0.0239. The hand fit can't show which slope belongs to the height the waves
are measured at, and nothing showed that WP1 had been left 3 cm lower than at the check.

## Decisions

1. **Calibrate around where WP1 measures, as the lab already does.** Start with the tip at its
   shallowest, 3 cm above the hole WP1 measures at, and lower it one hole at a time to 3 cm below
   (±3 cm covers waves up to 6 cm high). Then raise it back to the middle hole and leave it
   there: that is the height catman zeroes at. The heights count from the first hole, positive
   per cm lowered (lowering the probe is the water rising on it): `0,1,2,3,4,5,6,3`. Where
   still water is never needs to be known: adding a constant to every height leaves the slope,
   the residuals and the curvature unchanged. The range is symmetric about the middle hole, so
   the straight line's slope is the slope there, even on a curved probe (within 0.1 % on
   2026-12-04's WP1, at 4, 7 and 10 cm).
2. **Steps are found, not marked.** A still step is a stretch of at least 3 s where the channel's
   spread over 1 s is below 20 × its quiet spread (the record's 5th percentile). The count must
   equal the heights given, or the tool lists the steps it found and stops.
3. **A step's reading is its mean**, as in our calibrations. **One straight line over the
   steps**, as catman takes it, with each residual. With 5 or more steps, a quadratic gives the
   slope at the lowest and highest height: the curvature. A height held twice (the middle hole,
   on the way down and at the end) gives the zero's drift during the calibration: last reading
   minus first, in mm.
4. **Any channel unit.** Recorded in V, the slope is catman's m/V. Recorded in m (the channel
   already scaled), it is a factor: catman's new slope = old × factor (2026-12-04's check:
   0.0237 × 1.0206 = 0.0242).
5. **In `rig_controller`, next to `catman_bin`**, like `transfer_function`; installed as a
   program.

## Changes

### 1. `rig_controller/src/probe_calibration.py`, new

```python
#!/usr/bin/env python3
"""
Static calibration of a wave probe from a catman record: the slope over the still steps.

Record the probe in still water while it is moved hole by hole in a known order of heights:
from the shallowest hole down one hole at a time, then back to the middle hole and left there,
e.g. 0, 1, 2, 3, 4, 5, 6, 3 cm (counted from the first hole, positive per cm lowered). This
finds the still steps in the record, pairs them with the heights in order, and fits the slope
(height per unit of the channel: m/V for a channel in V, a correction factor for a channel
already in m), the largest residual, and how far a height held twice moved between the first
and the last time (drift during the calibration).
"""

import argparse
import sys

import numpy as np

from catman_bin import read_catman_bin

STILL_WINDOW_S = 1.0       # the spread of the channel is taken over this long
STILL_FACTOR = 20.0        # still: spread below this x the record's quiet spread (its 5 %)
STEP_MIN_S = 3.0           # a still step lasts at least this long
STEP_EDGE_S = 0.5          # dropped at each end of a step (the probe settling)


def still_steps(values: np.ndarray, dt: float) -> list[tuple[float, float, float]]:
    """Return (start [s], length [s], mean) of each still stretch, in order."""
    window = max(3, int(round(STILL_WINDOW_S / dt)))
    padded = np.pad(values, window // 2, mode='edge')   # the record's ends count as still
    kernel = np.ones(window) / window
    mean = np.convolve(padded, kernel, mode='valid')[:len(values)]
    square = np.convolve(padded ** 2, kernel, mode='valid')[:len(values)]
    spread = np.sqrt(np.maximum(square - mean ** 2, 0.0))
    still = spread < STILL_FACTOR * np.percentile(spread, 5)
    steps = []
    edges = np.flatnonzero(np.diff(np.concatenate([[0], still.astype(int), [0]])))
    edge = int(round(STEP_EDGE_S / dt))
    for start, stop in zip(edges[::2], edges[1::2]):
        if (stop - start) * dt < STEP_MIN_S:
            continue
        steps.append((start * dt, (stop - start) * dt,
                      float(np.mean(values[start + edge:stop - edge]))))
    return steps


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Static calibration of a wave probe from a catman record: the slope over '
                    'the still steps.')
    parser.add_argument('record', help='catman binary record (.BIN) of the calibration')
    parser.add_argument('--channel', default='WP1', help='the probe channel (default WP1)')
    parser.add_argument('--heights-cm', required=True,
                        help='the heights in the order they were held, counted from the first '
                             'hole, positive per cm lowered, e.g. 0,1,2,3,4,5,6,3')
    args = parser.parse_args(argv)
    heights_m = np.array([float(h) for h in args.heights_cm.split(',')]) / 100.0
    dt, channels = read_catman_bin(args.record)
    if args.channel not in channels:
        print(f'{args.record}: no channel {args.channel}; it has {", ".join(channels)}',
              file=sys.stderr)
        return 1
    steps = still_steps(channels[args.channel], dt)
    if len(steps) != len(heights_m):
        print(f'{len(steps)} still steps found, {len(heights_m)} heights given:', file=sys.stderr)
        for start, length, level in steps:
            print(f'  {start:7.1f} s  {length:5.1f} s  {level:.5f}', file=sys.stderr)
        return 1
    readings = np.array([level for _, _, level in steps])
    slope, intercept = np.polyfit(readings, heights_m, 1)
    residual_m = heights_m - (slope * readings + intercept)
    print(f'record       {args.record}, {args.channel}, {len(steps)} still steps')
    print(' height [cm]  at [s]   reading     residual [mm]')
    for height, (start, _, level), residual in zip(heights_m, steps, residual_m):
        print(f'  {height * 100:+6.1f}   {start:7.1f}  {level:10.5f}  {residual * 1000:+6.2f}')
    print(f'slope        {slope:.5f} per unit of {args.channel} (m/V for a channel in V)')
    print(f'residual     largest {np.abs(residual_m).max() * 1000:.2f} mm')
    if len(steps) >= 5:              # a bow shows as a slope that changes along the range
        derivative = np.polyder(np.polyfit(readings, heights_m, 2))
        lowest, highest = (np.polyval(derivative, readings[np.argmin(heights_m)]),
                           np.polyval(derivative, readings[np.argmax(heights_m)]))
        print(f'curvature    slope {lowest:.5f} at the lowest height, {highest:.5f} at the '
              f'highest ({(highest / lowest - 1) * 100:+.1f} %)')
    for height in np.unique(heights_m):  # a height held twice: how far the reading moved
        repeats = readings[heights_m == height]
        if len(repeats) >= 2:
            print(f'drift        {(repeats[-1] - repeats[0]) * slope * 1000:+.2f} mm at '
                  f'{height * 100:+.1f} cm, from the first time to the last')
    return 0


if __name__ == '__main__':
    sys.exit(main())
```

### 2. `rig_controller/CMakeLists.txt`

Next to `transfer_function`'s install (lines 76–80):

```cmake
# Transfer function and gain from a run and a catman record (see the script's docstring).
install(PROGRAMS src/transfer_function.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME transfer_function
)
# A wave probe's static calibration from a catman record (see the script's docstring).
install(PROGRAMS src/probe_calibration.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME probe_calibration
)
```

## Tests (Claude's)

`rig_controller/test/test_probe_calibration.py`, new, on records written with
`test_catman_bin.py`'s `write_catman_bin()`: still steps at known levels with noise, joined by
1–2 s ramps.

1. **A straight probe:** 0.0240 m/V and eight steps `0,1,2,3,4,5,6,3`: slope 0.0240 within
   0.1 %, residuals below 0.05 mm, drift 0 at +3.0 cm.
2. **A curved probe** (2026-12-04's quadratic): slope as the 13-point fit (0.02339), curvature
   about +6 %.
3. **A channel in m**, scaled 2 % low: the factor 1.020.
4. **Drift:** the return to the middle hole 0.5 mm above the first time there: `+0.50 mm at
   +3.0 cm`; no drift line when no height is held twice.
5. **The step count is checked:** one height too many or too few prints the steps found, exit 1.
6. **A missing channel** names the channels there, exit 1.
7. **Steps at the record's ends** (no ramp before the first or after the last) are found.
8. **Noise 4× higher on some steps** than on others (as on 2026-12-04) still gives every step.

## Docs (Claude's)

- `COMMISSIONING.md`, *Before experiments*, the calibration bullet: the procedure of decision 1,
  and the command below.
- `LAB_PERSONNEL.md`, next to *Transfer gain from a run*: *Calibrating a wave probe*, the same.

## Check (laptop, the stick's records)

```bash
cd ~/ros_ws && colcon build --packages-select rig_controller
cd ~/wave_sessions/2026-12-04_check5
ros2 run rig_controller probe_calibration cAL_probe412.bin --heights-cm 0,1,2,3,4,5,6,7,8,9,10,11,12,13
ros2 run rig_controller probe_calibration check_probe412.bin --heights-cm 0,2,0,-2
```

Pass (step means, run from a scratch copy on 2026-12-07):
- `cAL_probe412.bin`: 14 steps, readings −6.41399 … −0.85396, slope 0.02340,
  largest residual 0.62 mm, curvature 0.02268 → 0.02411 (+6.3 %).
- `check_probe412.bin`: 4 steps, 0 / 0.01937 / 0.00001 / −0.01982, factor 1.02072, drift
  +0.02 mm at +0.0 cm.
