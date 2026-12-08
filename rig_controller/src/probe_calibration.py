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

from catman_bin import read_catman_bin
import numpy as np

STILL_WINDOW_S = 1.0
STILL_FACTOR = 20.0
STEP_MIN_S = 3.0
STEP_EDGE_S = 0.5


def still_steps(values: np.ndarray, dt: float) -> list[tuple[float, float, float]]:
    """Return (start [s], length [s], mean) of each still stretch, in order."""
    window = max((3, int(round(STILL_WINDOW_S / dt))))
    padded = np.pad(values, window // 2, mode='edge')
    kernel = np.ones(window) / window
    mean = np.convolve(padded, kernel, mode='valid')[:len(values)]
    square = np.convolve(padded**2, kernel, mode='valid')[:len(values)]
    std = np.sqrt(np.maximum(square - mean ** 2, 0.0))
    still = std < STILL_FACTOR * np.percentile(std, 5)
    steps = []
    edges = np.flatnonzero(np.diff(np.concatenate(([0], still.astype(int), [0]))))
    edge = int(round(STEP_EDGE_S / dt))
    for start, stop in zip(edges[::2], edges[1::2]):
        if (stop - start) * dt < STEP_MIN_S:
            continue
        steps.append((start*dt, (stop-start)*dt,
                      float(np.mean(values[start + edge:stop - edge]))))
    return steps


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Static calibration of a wave probe from a catman record: the slope over '
                    'the still steps.')
    parser.add_argument('record', help='catman binary record (.BIN) of the calibration')
    parser.add_argument('--channel', default='WP1', help='the channel to calibrate (default: WP1)')
    parser.add_argument('--heights-cm', required=True,
                        help='the heights in the order they were held, counted from the first '
                             'hole, positive per cm lowered, e.g. 0,1,2,3,4,5,6,3')
    parser.add_argument('--discard-step', default='', metavar='N,N',
                        help='leave these still steps out of the fit (counted from 1, as the '
                             'step list numbers them), e.g. 9 or 9,16 where the probe stuck')
    args = parser.parse_args(argv)
    heights_m = np.array([float(h) for h in args.heights_cm.split(',')]) / 100.0
    discard_numbers = sorted({int(number) for number in args.discard_step.split(',') if number})
    dt, channels = read_catman_bin(args.record)
    if args.channel not in channels:
        print(f'{args.record}: no channel {args.channel}; it has {", ".join(channels)}',
              file=sys.stderr)
        return 1
    found = still_steps(channels[args.channel], dt)
    for number in discard_numbers:
        if not 1 <= number <= len(found):
            print(f'--discard-step {number}: there are {len(found)} still steps', file=sys.stderr)
            return 1
    steps = [step for number, step in enumerate(found, start=1) if number not in discard_numbers]
    if len(steps) != len(heights_m):
        discarded_text = f', {len(discard_numbers)} discarded' if discard_numbers else ''
        print(f'{len(found)} still steps found{discarded_text}, {len(heights_m)} heights given:', 
              file=sys.stderr)
        for number, (start, length, level) in enumerate(found, start=1):
            mark = '  discarded' if number in discard_numbers else ''
            print(f'  {number:2d}  {start:7.1f} s  {length:5.1f} s  {level:.5f}{mark}', 
                  file=sys.stderr)
        return 1
    readings = np.array([level for _, _, level in steps])
    slope, intercept = np.polyfit(readings, heights_m, 1)
    residual_m = heights_m - (slope * readings + intercept)
    print(f'record       {args.record}, {args.channel}, {len(steps)} still steps')
    for number in discard_numbers:
        start, length, level = found[number - 1]
        print(f'discarded    step {number} at {start:.1f} s ({length:.1f} s), reading {level:.5f}')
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
