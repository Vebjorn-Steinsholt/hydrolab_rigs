"""
Tests for src/probe_calibration.py, on catman records written with test_catman_bin's writer.

Each record is a calibration as the lab takes it: the probe held still at each hole for about
10 s, moved 1-2 s between holes, at 200 Hz. A still step reads the probe's level for its height
plus noise; the moves are straight ramps. By default the record starts and ends with 2 s of the
probe being handled (it swings about the first and the last level), so the still steps lie
inside the record; one test puts them at its very ends.

The probe is given as reading(height): a straight one (0.0240 m/V), or 2026-12-04's WP1, whose
slope rises from 0.02268 m/V at -6.414 V to 0.02411 m/V at -0.854 V (cAL_probe412.bin, 14 holes
0-13 cm). The tool must give those back.

    cd ~/ros_ws/src/hydrolab_rigs
    python3 -m pytest rig_controller/test/test_probe_calibration.py -v
"""

import importlib.util
import pathlib
import re
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from test_catman_bin import write_catman_bin  # noqa: E402

SRC = pathlib.Path(__file__).resolve().parents[1] / 'src'
sys.path.insert(0, str(SRC))  # probe_calibration imports catman_bin from there
_spec = importlib.util.spec_from_file_location('probe_calibration', SRC / 'probe_calibration.py')
pc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pc)

DT_S = 0.005                     # 200 Hz, as ladertanken records
HOLD_S = 10.0                    # a hole is held about this long
NOISE_V = 0.0005                 # the probe's noise at a still step (12-04: about 0.5 mV)
LAB_HEIGHTS_CM = [0, 1, 2, 3, 4, 5, 6, 3]   # decision 1: down hole by hole, back to the middle

STRAIGHT_SLOPE = 0.0240          # m/V
STRAIGHT_ZERO_V = -3.0           # the reading at the first hole

# 2026-12-04's WP1, d(height)/d(reading):
#   CURVED_SLOPE_LOW + CURVED_BEND x (reading - CURVED_LOW_V)
CURVED_LOW_V, CURVED_HIGH_V = -6.414, -0.854
CURVED_SLOPE_LOW, CURVED_SLOPE_HIGH = 0.02268, 0.02411
CURVED_BEND = (CURVED_SLOPE_HIGH - CURVED_SLOPE_LOW) / (CURVED_HIGH_V - CURVED_LOW_V)


def straight_reading(height_m):
    return STRAIGHT_ZERO_V + np.asarray(height_m) / STRAIGHT_SLOPE


def curved_reading(height_m):
    """Invert height = slope_low x u + bend / 2 x u^2, u = reading - CURVED_LOW_V."""
    height_m = np.asarray(height_m)
    u = (-CURVED_SLOPE_LOW + np.sqrt(CURVED_SLOPE_LOW ** 2 + 2 * CURVED_BEND * height_m)) \
        / CURVED_BEND
    return CURVED_LOW_V + u


def calibration_record(path, levels, *, noise=None, hold_s=HOLD_S, handled_s=2.0, seed=0,
                       channel='WP1'):
    """
    Write a record of still steps at the given levels and return its path.

    noise: each step's noise (default NOISE_V for all). The moves between steps take 1-2 s.
    handled_s: how long the probe swings about the first and the last level at the ends.
    The record has the time channel and WM_Position next to the probe's channel.
    """
    rng = np.random.default_rng(seed)
    noise = [NOISE_V] * len(levels) if noise is None else noise
    pieces = []
    if handled_s:
        t = np.arange(int(handled_s / DT_S)) * DT_S
        pieces.append(levels[0] + 0.3 * np.sin(2 * np.pi * 1.5 * t))
    for i, (level, sigma) in enumerate(zip(levels, noise)):
        pieces.append(level + rng.normal(0, sigma, int(hold_s / DT_S)))
        if i + 1 < len(levels):
            move_s = rng.uniform(1.0, 2.0)
            pieces.append(np.linspace(level, levels[i + 1], int(move_s / DT_S) + 2)[1:-1])
    if handled_s:
        t = np.arange(int(handled_s / DT_S)) * DT_S
        pieces.append(levels[-1] + 0.3 * np.sin(2 * np.pi * 1.5 * t))
    probe = np.concatenate(pieces)
    n = len(probe)
    return write_catman_bin(path, {'Time  1 - default sample rate': np.arange(n) * DT_S,
                                   'WM_Position': 250 + rng.normal(0, 0.05, n),
                                   channel: probe})


def run(capsys, record, heights_cm, *extra):
    """Run the tool; return (exit code, stdout, stderr). = lets the heights start with a minus."""
    code = pc.main([record, '--heights-cm=' + ','.join(str(h) for h in heights_cm), *extra])
    out, err = capsys.readouterr()
    return code, out, err


def number_after(label, out):
    match = re.search(rf'^{label}\s+(?:largest\s+)?([-+\d.]+)', out, re.M)
    assert match, f'no "{label}" line in:\n{out}'
    return float(match.group(1))


def curvature_percent(out):
    match = re.search(r'^curvature .*\(([-+\d.]+) %\)', out, re.M)
    assert match, f'no curvature line in:\n{out}'
    return float(match.group(1))


def drift_lines(out):
    return re.findall(r'^drift\s+([-+\d.]+) mm at ([-+\d.]+) cm', out, re.M)


def listed_steps(err):
    """The refusal's step list: (number, reading, discarded) per step."""
    return [(int(number), float(level), bool(mark)) for number, level, mark in
            re.findall(r'^\s+(\d+)\s+[\d.]+ s\s+[\d.]+ s\s+(-?[\d.]+)(  discarded)?$',
                       err, re.M)]


def discarded_lines(out):
    """The result's discarded lines: (step number, reading)."""
    return [(int(number), float(level)) for number, level in
            re.findall(r'^discarded\s+step (\d+) at [\d.]+ s \([\d.]+ s\), reading (-?[\d.]+)$',
                       out, re.M)]


def residuals_mm(out):
    """Return the table's residual column."""
    return [float(m) for m in re.findall(r'^\s+[-+\d.]+\s+[\d.]+\s+-?[\d.]+\s+([-+\d.]+)$',
                                         out, re.M)]


# ---------------------------------------------------------------- the fit

def test_straight_probe(tmp_path, capsys):
    """1. 0.0240 m/V, the lab's eight steps: the slope within 0.1 %, no residual, no drift."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'straight.bin', levels)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM)
    assert code == 0, err
    assert '8 still steps' in out
    assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)
    residuals = residuals_mm(out)
    assert len(residuals) == 8
    assert max(abs(r) for r in residuals) < 0.05
    assert number_after('residual', out) < 0.05
    assert drift_lines(out) == [('+0.00', '+3.0')] or drift_lines(out) == [('-0.00', '+3.0')]


def test_straight_probe_step_levels(tmp_path):
    """still_steps() itself: one step per hole, each at its level, in order, about 10 s long."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'straight.bin', levels)
    dt, channels = pc.read_catman_bin(record)
    steps = pc.still_steps(channels['WP1'], dt)
    assert len(steps) == 8
    starts = [start for start, _, _ in steps]
    assert starts == sorted(starts)
    for (_, length, level), expected in zip(steps, levels):
        assert level == pytest.approx(expected, abs=3 * NOISE_V / np.sqrt(8 * 200))
        assert HOLD_S - 1.5 < length < HOLD_S + 1.5


def test_curved_probe(tmp_path, capsys):
    """2. 12-04's WP1 over its 14 holes: the 13-point fit's slope, curvature about +6 %."""
    heights_cm = list(range(14))
    levels = curved_reading(np.array(heights_cm) / 100)
    assert levels[0] == pytest.approx(CURVED_LOW_V)
    record = calibration_record(tmp_path / 'curved.bin', levels)
    code, out, err = run(capsys, record, heights_cm)
    assert code == 0, err
    assert number_after('slope', out) == pytest.approx(0.02339, rel=2e-3)
    assert curvature_percent(out) == pytest.approx(
        (CURVED_SLOPE_HIGH / CURVED_SLOPE_LOW - 1) * 100, abs=0.2)
    assert 0.5 < number_after('residual', out) < 0.8          # 12-04: 0.62 mm


def test_curved_probe_symmetric_range_gives_middle_slope(tmp_path, capsys):
    """Decision 1: ±3 cm about a hole gives the slope at that hole, within 0.1 %, curved or not."""
    for middle_cm in (4, 7, 10):
        heights_cm = [middle_cm + d for d in (-3, -2, -1, 0, 1, 2, 3, 0)]
        levels = curved_reading(np.array(heights_cm) / 100)
        record = calibration_record(tmp_path / f'middle{middle_cm}.bin', levels)
        code, out, err = run(capsys, record, [h - heights_cm[0] for h in heights_cm])
        assert code == 0, err
        at_middle = CURVED_SLOPE_LOW + CURVED_BEND * (curved_reading(middle_cm / 100)
                                                      - CURVED_LOW_V)
        assert number_after('slope', out) == pytest.approx(at_middle, rel=1e-3), middle_cm


def test_heights_offset_changes_nothing(tmp_path, capsys):
    """Decision 1: a constant added to every height changes no slope, residual or curvature."""
    levels = curved_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'curved.bin', levels)
    _, out_first_hole, _ = run(capsys, record, LAB_HEIGHTS_CM)
    _, out_middle, _ = run(capsys, record, [h - 3 for h in LAB_HEIGHTS_CM])
    for label in ('slope', 'residual'):
        assert number_after(label, out_first_hole) == number_after(label, out_middle)
    assert curvature_percent(out_first_hole) == curvature_percent(out_middle)
    assert residuals_mm(out_first_hole) == residuals_mm(out_middle)


def test_channel_in_metres(tmp_path, capsys):
    """3. The channel already in m but scaled 2 % low: the factor 1.020."""
    heights_m = np.array(LAB_HEIGHTS_CM) / 100
    levels = 0.012 + heights_m / 1.02
    record = calibration_record(tmp_path / 'metres.bin', levels, noise=[0.00001] * 8)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM)
    assert code == 0, err
    assert number_after('slope', out) == pytest.approx(1.020, abs=0.0005)


# ---------------------------------------------------------------- drift

def test_drift_at_the_middle_hole(tmp_path, capsys):
    """4. Back at the middle hole 0.5 mm above the first time there: +0.50 mm at +3.0 cm."""
    heights_m = np.array(LAB_HEIGHTS_CM) / 100
    levels = straight_reading(heights_m)
    levels[-1] += 0.0005 / STRAIGHT_SLOPE
    record = calibration_record(tmp_path / 'drift.bin', levels)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM)
    assert code == 0, err
    assert drift_lines(out) == [('+0.50', '+3.0')]


def test_no_drift_line_without_a_repeated_height(tmp_path, capsys):
    """4. Every height held once: no drift line."""
    heights_cm = [0, 1, 2, 3, 4, 5, 6]
    record = calibration_record(tmp_path / 'once.bin',
                                straight_reading(np.array(heights_cm) / 100))
    code, out, err = run(capsys, record, heights_cm)
    assert code == 0, err
    assert drift_lines(out) == []


# ---------------------------------------------------------------- refusals

@pytest.mark.parametrize('heights_cm', [LAB_HEIGHTS_CM + [3], LAB_HEIGHTS_CM[:-1]],
                         ids=['one too many', 'one too few'])
def test_step_count_is_checked(tmp_path, capsys, heights_cm):
    """5. The heights don't match the steps: every step found is listed, exit 1, no fit."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'straight.bin', levels)
    code, out, err = run(capsys, record, heights_cm)
    assert code == 1
    assert f'8 still steps found, {len(heights_cm)} heights given' in err
    listed = listed_steps(err)
    assert [number for number, _, _ in listed] == list(range(1, 9)), err
    np.testing.assert_allclose([level for _, level, _ in listed], levels, atol=1e-4)
    assert not any(discarded for _, _, discarded in listed)
    assert 'slope' not in out


def test_missing_channel(tmp_path, capsys):
    """6. --channel names a channel the record hasn't: the ones it has are named, exit 1."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'straight.bin', levels)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM, '--channel', 'WP2')
    assert code == 1
    assert 'no channel WP2' in err
    assert 'it has WM_Position, WP1' in err     # catman_bin leaves the time channel out
    assert out == ''


def test_other_channel_by_name(tmp_path, capsys):
    """--channel picks the probe's channel when it isn't WP1."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'wp2.bin', levels, channel='WP2')
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM, '--channel', 'WP2')
    assert code == 0, err
    assert 'WP2, 8 still steps' in out
    assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)


# ---------------------------------------------------------------- finding the steps

def test_steps_at_the_record_ends(tmp_path, capsys):
    """7. No handling before the first step or after the last, and both only 4 s: still found."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    record = calibration_record(tmp_path / 'ends.bin', levels, handled_s=0, hold_s=4.0)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM)
    assert code == 0, err
    assert '8 still steps' in out
    assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)
    dt, channels = pc.read_catman_bin(record)
    steps = pc.still_steps(channels['WP1'], dt)
    assert steps[0][0] == 0.0
    assert steps[-1][0] + steps[-1][1] == pytest.approx(len(channels['WP1']) * dt)


def test_noisier_steps_are_still_steps(tmp_path, capsys):
    """8. Five of the eight steps 4x noisier than the others (as on 12-04): every step found."""
    levels = straight_reading(np.array(LAB_HEIGHTS_CM) / 100)
    noise = [NOISE_V * k for k in (1, 4, 4, 1, 4, 4, 1, 4)]
    record = calibration_record(tmp_path / 'noisy.bin', levels, noise=noise)
    code, out, err = run(capsys, record, LAB_HEIGHTS_CM)
    assert code == 0, err
    assert '8 still steps' in out
    assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)
    assert number_after('residual', out) < 0.1


# ---------------------------------------------------------------- discarding steps

# 2026-12-07's WP1 calibration: down to 14 cm, the probe stuck for about 5 s on the way to 16 cm
# (1.6 mm short of 14 cm), on down to 24 cm, back to 14 cm. Step 9 is the stuck one.
STUCK_HEIGHTS_CM = [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 14]
STUCK_AFTER = 8                  # the stuck step comes after the 8th height, 14 cm
STUCK_SHORT_M = 0.0016


def stuck_record(path):
    """Write the record with the stuck step; return (path, levels of the 14 real steps)."""
    levels = straight_reading(np.array(STUCK_HEIGHTS_CM) / 100)
    stuck_level = straight_reading(STUCK_HEIGHTS_CM[STUCK_AFTER - 1] / 100 - STUCK_SHORT_M)
    with_stuck = np.insert(levels, STUCK_AFTER, stuck_level)
    record = calibration_record(path, with_stuck)
    return record, levels, float(stuck_level)


def test_stuck_step_without_discard_is_refused(tmp_path, capsys):
    """The stuck step makes 15 steps for 14 heights: refused, the steps listed numbered 1-15."""
    record, _, stuck_level = stuck_record(tmp_path / 'stuck.bin')
    code, out, err = run(capsys, record, STUCK_HEIGHTS_CM)
    assert code == 1
    assert '15 still steps found, 14 heights given' in err
    listed = listed_steps(err)
    assert [number for number, _, _ in listed] == list(range(1, 16)), err
    assert listed[STUCK_AFTER][1] == pytest.approx(stuck_level, abs=1e-4)
    assert out == ''


def test_discarding_the_stuck_step(tmp_path, capsys):
    """--discard-step 9: the fit over the 14 real steps is clean, and step 9 is named in it."""
    record, _, stuck_level = stuck_record(tmp_path / 'stuck.bin')
    code, out, err = run(capsys, record, STUCK_HEIGHTS_CM, '--discard-step', '9')
    assert code == 0, err
    assert '14 still steps' in out
    assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)
    assert number_after('residual', out) < 0.05
    assert len(residuals_mm(out)) == 14
    discarded = discarded_lines(out)
    assert [number for number, _ in discarded] == [9]
    assert discarded[0][1] == pytest.approx(stuck_level, abs=1e-4)
    assert drift_lines(out) in ([('+0.00', '+14.0')], [('-0.00', '+14.0')])


def test_stuck_step_labelled_as_its_neighbour_spoils_the_fit(tmp_path, capsys):
    """Why discard: the stuck step labelled 14 cm instead leaves a residual near 1.6 mm."""
    record, _, _ = stuck_record(tmp_path / 'stuck.bin')
    heights_cm = STUCK_HEIGHTS_CM[:STUCK_AFTER] + [14] + STUCK_HEIGHTS_CM[STUCK_AFTER:]
    code, out, err = run(capsys, record, heights_cm)
    assert code == 0, err
    assert number_after('residual', out) > 1.0


def test_discarding_two_steps(tmp_path, capsys):
    """--discard-step 9,15 (in either order, or repeated): both out, both named, in order."""
    record, levels, _ = stuck_record(tmp_path / 'stuck.bin')
    heights_cm = STUCK_HEIGHTS_CM[:-1]               # the return to 14 cm discarded as well
    for discard in ('9,15', '15,9', '9,15,9'):
        code, out, err = run(capsys, record, heights_cm, '--discard-step', discard)
        assert code == 0, (discard, err)
        assert '13 still steps' in out
        assert [number for number, _ in discarded_lines(out)] == [9, 15], discard
        assert discarded_lines(out)[1][1] == pytest.approx(levels[-1], abs=1e-4)
        assert number_after('slope', out) == pytest.approx(STRAIGHT_SLOPE, rel=1e-3)
        assert drift_lines(out) == []


def test_discard_with_wrong_count_marks_the_discarded_step(tmp_path, capsys):
    """Discarded, but the heights still don't match: refused, all steps listed, 9 marked."""
    record, _, _ = stuck_record(tmp_path / 'stuck.bin')
    code, out, err = run(capsys, record, STUCK_HEIGHTS_CM[:-1], '--discard-step', '9')
    assert code == 1
    assert '15 still steps found, 1 discarded, 13 heights given' in err
    listed = listed_steps(err)
    assert len(listed) == 15, err
    assert [number for number, _, discarded in listed if discarded] == [9]
    assert out == ''


@pytest.mark.parametrize('discard', ['0', '16', '9,16'])
def test_discard_outside_the_steps_is_refused(tmp_path, capsys, discard):
    """A step number that isn't 1-15: named, the step count given, exit 1, no fit."""
    record, _, _ = stuck_record(tmp_path / 'stuck.bin')
    code, out, err = run(capsys, record, STUCK_HEIGHTS_CM, '--discard-step', discard)
    assert code == 1
    bad = [n for n in discard.split(',') if not 1 <= int(n) <= 15][0]
    assert f'--discard-step {bad}: there are 15 still steps' in err
    assert out == ''
