"""
Tests for src/play_dat.py, without a controller.

Covers file reading, run splitting, the run table, measuring, the checks and the command line
(dry run), when play() sends each goal (goal_time_s), and the record (PlayRecord, TODO 59).
The last tests play a short file against fake_controller.py in a subprocess (TODO 59 and 66);
they need rclpy and rig_interfaces (source ~/ros_ws/install/setup.bash), else they skip.

    cd ~/ros_ws/src/hydrolab_rigs
    python3 -m pytest rig_controller/test/test_play_dat.py -v

PLAY_DAT=<path> tests another copy of play_dat.py.
"""

import csv
import importlib.util
import os
import pathlib
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

PLAY_DAT = os.environ.get(
    'PLAY_DAT', str(pathlib.Path(__file__).resolve().parents[1] / 'src' / 'play_dat.py'))
sys.path.insert(0, str(pathlib.Path(PLAY_DAT).resolve().parent))  # play_dat imports rig_limits
_spec = importlib.util.spec_from_file_location('play_dat', PLAY_DAT)
pd = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pd)

DT_S = 0.01
REPO = pathlib.Path(__file__).resolve().parents[2]
WAVEMAKERS = str(REPO / 'wavemaker_bringup' / 'config' / 'wavemakers.yaml')
OSCILLATOR = str(REPO / 'oscillator_bringup' / 'config' / 'oscillator.yaml')


# ---------------------------------------------------------------- helpers

def write_motion(path, columns, dt_s=DT_S):
    """Write a motion file: header (step in ms, channel count), interleaved float32."""
    data = np.column_stack(columns).astype('<f4')
    with open(path, 'wb') as f:
        np.array([round(dt_s * 1000), data.shape[1]], dtype='<i4').tofile(f)
        data.tofile(f)
    return path


def regular_run(period_s, amplitude_m, periods=10, ramp_periods=2, dt_s=DT_S):
    """Return a sin^2-ramped sine of whole periods that starts and ends at exactly 0."""
    n = int(round(periods * period_s / dt_s))
    t_s = np.arange(n + 1) * dt_s
    ramp_s = ramp_periods * period_s
    envelope = np.ones_like(t_s)
    up = t_s < ramp_s
    down = t_s > t_s[-1] - ramp_s
    envelope[up] = np.sin(np.pi / 2 * t_s[up] / ramp_s) ** 2
    envelope[down] = np.sin(np.pi / 2 * (t_s[-1] - t_s[down]) / ramp_s) ** 2
    x = amplitude_m * envelope * np.sin(2 * np.pi * t_s / period_s)
    x[0] = x[-1] = 0.0
    return x


def irregular_run(duration_s=60.0, amplitude_m=0.01, seed=1, dt_s=DT_S):
    """Sum of sines with random periods and phases, ramped to 0 at both ends."""
    rng = np.random.default_rng(seed)
    t_s = np.arange(int(round(duration_s / dt_s)) + 1) * dt_s
    x = np.zeros_like(t_s)
    for period_s, phase in zip(rng.uniform(0.6, 2.0, 30), rng.uniform(0, 2 * np.pi, 30)):
        x += np.sin(2 * np.pi * t_s / period_s + phase)
    x *= amplitude_m / np.abs(x).max()
    ramp = np.minimum(1.0, np.minimum(t_s, t_s[-1] - t_s) / 5.0)
    x *= np.sin(np.pi / 2 * ramp) ** 2
    x[0] = x[-1] = 0.0
    return x


def join(parts):
    """parts: list of rest lengths in s (float) and runs (arrays) -> one signal."""
    out = []
    for part in parts:
        out.append(np.zeros(int(round(part / DT_S))) if np.isscalar(part) else part)
    return np.concatenate(out)


def three_runs():
    """5 s lead-in, three regular runs with gaps of 2 s and 4 s, 1 s at the end."""
    runs = [regular_run(1.0, 0.05), regular_run(0.8, 0.03), regular_run(1.2, 0.04)]
    return join([5.0, runs[0], 2.0, runs[1], 4.0, runs[2], 1.0]), runs


def write_table(path, rows):
    fields = ['run', 'start_s', 'end_s', 'kind', 'period_s', 'height_m', 'status']
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def table_rows():
    """Run table for three_runs(), with boundaries as the generator writes them."""
    _, runs = three_runs()
    rows, t_s = [], 5.0
    for index, (run, period_s, gap_s) in enumerate(zip(runs, (1.0, 0.8, 1.2), (2.0, 4.0, 1.0))):
        end_s = t_s + len(run) * DT_S
        rows.append({'run': index, 'start_s': f'{t_s:.2f}', 'end_s': f'{end_s:.2f}',
                     'kind': 'regular', 'period_s': period_s, 'height_m': 0.1, 'status': 'ok'})
        t_s = end_s + gap_s
    return rows


# ---------------------------------------------------------------- read_motion

def test_read_motion_round_trip(tmp_path):
    position = np.linspace(-0.1, 0.1, 50)
    trigger = (position > 0).astype(float)
    motion = pd.read_motion(write_motion(tmp_path / 'a.dat', [position, trigger]))
    assert motion.sample_interval_s == pytest.approx(DT_S)
    assert motion.channels == 2
    assert motion.data.shape == (50, 2)
    np.testing.assert_allclose(motion.data[:, 0], position, atol=1e-7)


def test_read_motion_too_small(tmp_path):
    path = tmp_path / 'a.dat'
    path.write_bytes(b'\x01\x00\x00')
    with pytest.raises(ValueError, match='too small'):
        pd.read_motion(path)


@pytest.mark.parametrize('header', [(0, 2), (-10, 2), (10, 0), (10, -1)])
def test_read_motion_bad_header(tmp_path, header):
    path = tmp_path / 'a.dat'
    with open(path, 'wb') as f:
        np.array(header, dtype='<i4').tofile(f)
        np.zeros(4, dtype='<f4').tofile(f)
    with pytest.raises(ValueError, match='must be positive'):
        pd.read_motion(path)


def test_read_motion_size_does_not_fit_channels(tmp_path):
    path = tmp_path / 'a.dat'
    with open(path, 'wb') as f:
        np.array([10, 2], dtype='<i4').tofile(f)
        np.zeros(5, dtype='<f4').tofile(f)  # 5 values, 2 channels
    with pytest.raises(ValueError, match='do not fit'):
        pd.read_motion(path)


def test_read_motion_header_only(tmp_path):
    path = tmp_path / 'a.dat'
    np.array([10, 2], dtype='<i4').tofile(path)
    with pytest.raises(ValueError, match='do not fit'):
        pd.read_motion(path)


def test_read_motion_non_finite(tmp_path):
    position = np.zeros(10)
    position[7] = np.nan
    path = write_motion(tmp_path / 'a.dat', [position, np.zeros(10)])
    with pytest.raises(ValueError, match='step 7, channel 0'):
        pd.read_motion(path)


# ---------------------------------------------------------------- select_channel

def motion_file(*columns):
    return pd.MotionFile(DT_S, len(columns), np.column_stack(columns).astype('<f4'))


def test_select_channel_by_name_and_index():
    motion = motion_file(np.full(4, 0.1), np.full(4, 1.0))
    np.testing.assert_allclose(pd.select_channel(motion, 'position'), 0.1, atol=1e-7)
    np.testing.assert_allclose(pd.select_channel(motion, 'trigger'), 1.0)
    np.testing.assert_allclose(pd.select_channel(motion, '1'), 1.0)
    assert pd.select_channel(motion, '0').dtype == np.float64


def test_select_channel_errors():
    motion = motion_file(np.full(4, 0.1), np.zeros(4))
    with pytest.raises(ValueError, match='unknown channel'):
        pd.select_channel(motion, 'X')
    with pytest.raises(ValueError, match='does not exist'):
        pd.select_channel(motion, '2')
    with pytest.raises(ValueError, match='all zeros'):
        pd.select_channel(motion, 'trigger')


# ---------------------------------------------------------------- rest_mask, stretches

def test_stretches():
    mask = np.array([0, 0, 1, 1, 1, 0, 1], dtype=bool)
    assert [(int(a), int(b)) for a, b in pd.stretches(mask)] == [(2, 5), (6, 7)]
    assert pd.stretches(np.zeros(5, dtype=bool)) == []
    assert [(int(a), int(b)) for a, b in pd.stretches(np.ones(3, dtype=bool))] == [(0, 3)]


def test_rest_mask_zeros_are_rest_motion_is_not():
    x = join([1.0, regular_run(1.0, 0.05), 1.0])
    rest = pd.rest_mask(x, DT_S, 0.0)
    assert rest[:90].all()
    assert rest[-90:].all()
    moving = rest[100:-100]
    assert not moving.any(), 'a sample exactly at a zero crossing must not count as rest'


# ---------------------------------------------------------------- goal_time_s

def sent_times(runs, latency_s, t_first_s=100.0):
    """
    When play() sends each goal, if each result comes latency_s after the run's last sample.

    The loop of play() without ROS: wait until goal_time_s, send, wait for the result.
    """
    t0_s, previous, now_s, sent = None, None, t_first_s - runs[0].gap_before_s, []
    for run in runs:
        due_s, on_timeline = pd.goal_time_s(run, previous, t0_s, now_s, DT_S)
        sent_s = max(now_s, due_s)
        if not on_timeline:
            t0_s = sent_s - run.start_sample * DT_S
        sent.append(sent_s)
        now_s = sent_s + len(run.values_m) * DT_S + latency_s
        previous = run
    return sent


def test_goals_follow_the_file_not_the_last_result():
    """50 ms late results: each goal still goes at its time in the file, nothing adds up."""
    x, _ = three_runs()
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    sent = sent_times(runs, latency_s=0.05)
    for run, t_s in zip(runs, sent):
        assert t_s - sent[0] == pytest.approx((run.start_sample - runs[0].start_sample) * DT_S,
                                              abs=1e-9)


def test_gap_before_after_a_skipped_run():
    """--runs 0,2: run 2 doesn't follow run 0 in the file, so its gap is played from the result."""
    x, _ = three_runs()
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    selected = [runs[0], runs[2]]
    sent = sent_times(selected, latency_s=0.05)
    end_0 = sent[0] + len(runs[0].values_m) * DT_S + 0.05
    assert sent[1] == pytest.approx(end_0 + runs[2].gap_before_s, abs=1e-9)


def test_result_after_the_next_start_sends_at_once():
    """A result later than the next run's time in the file: the goal goes at once."""
    x, _ = three_runs()
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    sent = sent_times(runs, latency_s=10.0)            # longer than any gap
    for i in (1, 2):
        assert sent[i] == pytest.approx(sent[i - 1] + len(runs[i - 1].values_m) * DT_S + 10.0)


# ---------------------------------------------------------------- split_runs

def test_split_runs_finds_runs_and_gaps():
    x, parts = three_runs()
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    assert [r.index for r in runs] == [0, 1, 2]
    for run, part in zip(runs, parts):
        assert abs(len(run.values_m) - len(part)) <= 3
    gaps = [r.gap_before_s for r in runs]
    np.testing.assert_allclose(gaps, [5.0, 2.0, 4.0], atol=3 * DT_S)


def test_split_runs_every_run_starts_and_ends_at_rest():
    x, _ = three_runs()
    for run in pd.split_runs(x, DT_S, upright_m=0.0):
        assert run.values_m[0] == 0.0
        assert run.values_m[-1] == 0.0


def test_split_runs_positions_are_upright_plus_values():
    x, _ = three_runs()
    for run in pd.split_runs(x, DT_S, upright_m=0.25):
        np.testing.assert_allclose(run.positions_m, 0.25 + run.values_m)


def test_split_runs_runs_cover_all_motion():
    x, _ = three_runs()
    covered = np.zeros(len(x), dtype=bool)
    for run in pd.split_runs(x, DT_S, upright_m=0.0):
        covered[run.start_sample:run.start_sample + len(run.values_m)] = True
    assert not (x[~covered] != 0).any()


def test_split_runs_short_pause_stays_in_run():
    run = regular_run(1.0, 0.05)
    x = join([2.0, run, 0.3, run, 2.0])
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    assert len(runs) == 1
    assert len(runs[0].short_pauses) == 1
    start_s, length_s = runs[0].short_pauses[0]
    assert length_s == pytest.approx(0.3, abs=3 * DT_S)
    assert start_s == pytest.approx(len(run) * DT_S, abs=3 * DT_S)


def test_split_runs_min_gap():
    run = regular_run(1.0, 0.05)
    x = join([2.0, run, 0.5, run, 2.0])
    assert len(pd.split_runs(x, DT_S, 0.0, min_gap_s=1.0)) == 1
    assert len(pd.split_runs(x, DT_S, 0.0, min_gap_s=0.4)) == 2


def test_split_runs_motion_at_file_start_and_end():
    x = regular_run(1.0, 0.05)[:-50]  # starts moving at sample 1, still moving at the end
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    assert len(runs) == 1
    assert runs[0].start_sample == 0
    assert runs[0].gap_before_s == 0.0
    assert len(runs[0].values_m) == len(x)


def test_split_runs_short_rest_at_file_ends_is_not_played():
    run = regular_run(1.0, 0.05)
    x = join([0.3, run, 0.5])  # both shorter than min_gap_s
    runs = pd.split_runs(x, DT_S, upright_m=0.0)
    assert len(runs) == 1
    assert runs[0].short_pauses == []
    assert len(runs[0].values_m) <= len(run) + 3
    assert runs[0].gap_before_s == pytest.approx(0.3, abs=3 * DT_S)


def test_split_runs_irregular_is_not_cut():
    x = join([2.0, irregular_run(), 2.0])
    assert len(pd.split_runs(x, DT_S, upright_m=0.0)) == 1


def test_split_runs_gap_threshold():
    run = regular_run(1.0, 0.05)
    noise = np.full(200, 1e-5)  # a near-zero offset, not exact zeros
    x = np.concatenate([np.zeros(100), run, noise, run, np.zeros(100)])
    assert len(pd.split_runs(x, DT_S, 0.0, gap_threshold_m=0.0)) == 1
    assert len(pd.split_runs(x, DT_S, 0.0, gap_threshold_m=1e-4)) == 2


def test_whole_file_run():
    x, _ = three_runs()
    runs = pd.whole_file_run(x, upright_m=0.1)
    assert len(runs) == 1
    assert runs[0].start_sample == 0
    np.testing.assert_allclose(runs[0].positions_m, 0.1 + x)


# ---------------------------------------------------------------- run table

def test_read_run_table_missing_file(tmp_path):
    assert pd.read_run_table(str(tmp_path / 'a.dat')) is None


def test_read_run_table_drops_skipped_rows(tmp_path):
    rows = table_rows()
    rows[1]['status'] = 'skipped'
    write_table(tmp_path / 'a.csv', rows)
    table = pd.read_run_table(str(tmp_path / 'a.dat'))
    assert [row['run'] for row in table] == ['0', '2']


def test_read_run_table_missing_column(tmp_path):
    (tmp_path / 'a.csv').write_text('run,start_s\n0,5.0\n')
    with pytest.raises(ValueError, match='end_s'):
        pd.read_run_table(str(tmp_path / 'a.dat'))


def test_apply_run_table_names_runs(tmp_path):
    x, _ = three_runs()
    write_table(tmp_path / 'a.csv', table_rows())
    table = pd.read_run_table(str(tmp_path / 'a.dat'))
    runs = pd.apply_run_table(pd.split_runs(x, DT_S, 0.0), table, DT_S)
    assert [r.kind for r in runs] == ['regular'] * 3
    assert [r.info['period_s'] for r in runs] == ['1.0', '0.8', '1.2']


def test_apply_run_table_count_mismatch():
    x, _ = three_runs()
    with pytest.raises(ValueError, match='lists 2 runs'):
        pd.apply_run_table(pd.split_runs(x, DT_S, 0.0), table_rows()[:2], DT_S)


@pytest.mark.parametrize('column', ['start_s', 'end_s'])
def test_apply_run_table_boundary_mismatch(column):
    x, _ = three_runs()
    rows = table_rows()
    rows[1][column] = f'{float(rows[1][column]) + 0.5:.2f}'
    rows = [{k: str(v) for k, v in row.items()} for row in rows]
    with pytest.raises(ValueError, match='run 1'):
        pd.apply_run_table(pd.split_runs(x, DT_S, 0.0), rows, DT_S)


# ---------------------------------------------------------------- measuring

def make_run(x, kind='unknown', upright_m=0.0, info=None):
    return pd.Run(0, 0, x, upright_m + x, 0.0, kind=kind, info=info or {})


def test_upward_zero_crossings_interpolated():
    t_s = np.arange(0, 3, DT_S)
    x = np.sin(2 * np.pi * (t_s - 0.123))  # crossings at 0.123 + n
    np.testing.assert_allclose(pd.upward_zero_crossings_s(x, DT_S), [0.123, 1.123, 2.123],
                               atol=1e-3)


def test_classify_regular_and_irregular():
    assert pd.classify_run(make_run(regular_run(1.0, 0.05, periods=20)), DT_S) == 'regular'
    assert pd.classify_run(make_run(irregular_run()), DT_S) == 'irregular'
    assert pd.classify_run(make_run(np.zeros(500)), DT_S) == 'unknown'


def test_describe_regular_run():
    d = pd.describe_run(make_run(regular_run(1.25, 0.05, periods=20), kind='regular'), DT_S)
    assert d['period_s'] == pytest.approx(1.25, rel=1e-3)
    assert d['amplitude_m'] == pytest.approx(0.05, rel=0.01)
    assert d['max_abs_m'] == pytest.approx(0.05, rel=0.01)
    assert d['peak_speed_mps'] == pytest.approx(2 * np.pi * 0.05 / 1.25, rel=0.02)
    assert d['duration_s'] == pytest.approx(len(regular_run(1.25, 0.05, periods=20)) * DT_S)
    assert d['source'] == 'measured'


def test_describe_irregular_run_has_peak_period_and_excursion():
    d = pd.describe_run(make_run(irregular_run(), kind='irregular'), DT_S)
    assert 0.6 <= d['period_s'] <= 2.0
    assert d['excursion_m'] > 0


def test_describe_table_period_wins():
    run = make_run(regular_run(1.0, 0.05), kind='regular', info={'period_s': '1.5'})
    d = pd.describe_run(run, DT_S)
    assert d['period_s'] == 1.5
    assert d['source'] == 'table'


# ---------------------------------------------------------------- check_run

LIMITS = {'upright_m': 0.0, 'minimum_m': -0.1, 'maximum_m': 0.1, 'max_velocity_mps': 0.5}


def test_check_run_ok():
    assert pd.check_run(make_run(regular_run(1.0, 0.05)), DT_S, **LIMITS) == []


def test_check_run_outside_travel():
    issues = pd.check_run(make_run(regular_run(2.0, 0.15)), DT_S, **LIMITS)
    assert any('travel' in issue for issue in issues)


def test_check_run_old_mm_file_fails_travel():
    issues = pd.check_run(make_run(regular_run(1.0, 0.05) * 1000), DT_S, **LIMITS)
    assert any('travel' in issue for issue in issues)


def test_check_run_too_fast():
    issues = pd.check_run(make_run(regular_run(0.5, 0.08)), DT_S, **LIMITS)  # ~1.0 m/s
    assert any('speed' in issue for issue in issues)


def test_check_run_not_at_upright():
    x = regular_run(1.0, 0.05)
    x[0] = 0.01
    issues = pd.check_run(make_run(x), DT_S, **LIMITS)
    assert any(issue.startswith('starts') for issue in issues)


def test_check_run_upright_offset():
    run = make_run(regular_run(1.0, 0.05), upright_m=0.3)
    assert pd.check_run(run, DT_S, upright_m=0.3, minimum_m=0.2, maximum_m=0.4,
                        max_velocity_mps=0.5) == []


# ---------------------------------------------------------------- parse_runs

def test_parse_runs():
    assert pd.parse_runs('', 4) == [0, 1, 2, 3]
    assert pd.parse_runs('2', 4) == [2]
    assert pd.parse_runs('1-3', 4) == [1, 2, 3]
    assert pd.parse_runs('0,3', 4) == [0, 3]


@pytest.mark.parametrize('text', ['4', '3-4', '0,9'])
def test_parse_runs_out_of_range(text):
    with pytest.raises(ValueError):
        pd.parse_runs(text, 4)


# ---------------------------------------------------------------- main (dry run only)

def dry_run(tmp_path, *extra, table=True, limits=('--min-m', '-0.1', '--max-m', '0.1',
                                                  '--max-velocity-mps', '0.54')):
    x, _ = three_runs()
    path = write_motion(tmp_path / 'a.dat', [x, (x != 0).astype(float)])
    if table:
        write_table(tmp_path / 'a.csv', table_rows())
    return pd.main(['play_dat', str(path), *limits, '--dry-run', *extra])


def test_main_dry_run_ok(tmp_path, capsys):
    assert dry_run(tmp_path) == 0
    out = capsys.readouterr().out
    assert out.count(' OK') == 3
    assert 'regular' in out
    assert not list(tmp_path.glob('*_played_*'))  # a dry run writes no record (TODO 59)


def test_main_dry_run_without_table_measures(tmp_path, capsys):
    assert dry_run(tmp_path, table=False) == 0
    out = capsys.readouterr().out
    assert 'no run table' in out
    assert out.count('regular') == 3


def test_main_selected_runs(tmp_path, capsys):
    assert dry_run(tmp_path, '--runs', '1') == 0
    assert capsys.readouterr().out.count(' OK') == 1


def test_main_problems_stop_before_ros(tmp_path, capsys):
    tight = ('--min-m', '-0.01', '--max-m', '0.01', '--max-velocity-mps', '0.54')
    x, _ = three_runs()
    path = write_motion(tmp_path / 'a.dat', [x])
    assert pd.main(['play_dat', str(path), *tight]) == 1  # no --dry-run, but nothing is sent
    assert 'travel' in capsys.readouterr().out


def test_main_bad_file(tmp_path, capsys):
    path = tmp_path / 'a.dat'
    path.write_bytes(b'abc')
    assert pd.main(['play_dat', str(path), '--min-m', '-0.1', '--max-m', '0.1',
                    '--max-velocity-mps', '0.5']) == 2
    assert 'error' in capsys.readouterr().err


def test_main_table_for_another_file(tmp_path, capsys):
    rows = table_rows()[:2]
    x, _ = three_runs()
    path = write_motion(tmp_path / 'a.dat', [x])
    write_table(tmp_path / 'a.csv', rows)
    assert pd.main(['play_dat', str(path), '--min-m', '-0.1', '--max-m', '0.1',
                    '--max-velocity-mps', '0.54', '--dry-run']) == 2
    assert 'lists 2 runs' in capsys.readouterr().err


def test_main_bad_runs_argument(tmp_path):
    assert dry_run(tmp_path, '--runs', '7') == 2


# ---------------------------------------------------------------- limits from the yaml (item 40)
# play_dat with the rig name.

def test_name_takes_the_limits_from_the_yaml(tmp_path, capsys, ladertanken_yaml):
    assert dry_run(tmp_path, limits=('ladertanken', '--config', WAVEMAKERS)) == 0
    out = capsys.readouterr().out
    limits = ladertanken_yaml
    assert (f'limits from wavemakers.yaml (ladertanken): {limits.min_m:+.5f}..{limits.max_m:+.5f} m, '
            f'{limits.max_velocity_mps:.4f} m/s') in out
    assert 'namespace /wavemakers/ladertanken' in out
    assert out.count(' OK') == 3


def test_name_after_the_options(tmp_path, capsys):
    """The name works anywhere, not only straight after the file (parse_intermixed_args)."""
    assert dry_run(tmp_path, 'ladertanken', limits=('--config', WAVEMAKERS)) == 0
    assert 'limits from wavemakers.yaml (ladertanken)' in capsys.readouterr().out


def test_name_without_config_uses_the_default_yaml(tmp_path, capsys, monkeypatch):
    """The short form: no --config, the installed yaml (here the repository's)."""
    monkeypatch.setattr(pd.rig_limits, 'default_config_path', lambda rig: WAVEMAKERS)
    assert dry_run(tmp_path, limits=('ladertanken',)) == 0
    assert 'limits from wavemakers.yaml (ladertanken)' in capsys.readouterr().out


def test_option_overrides_one_value(tmp_path, capsys, ladertanken_yaml):
    assert dry_run(tmp_path, limits=('ladertanken', '--config', WAVEMAKERS,
                                     '--max-m', '0.1')) == 0
    out = capsys.readouterr().out
    limits = ladertanken_yaml
    assert f'--max-m overridden: {limits.min_m:+.5f}..+0.10000 m, {limits.max_velocity_mps:.4f} m/s' in out


def test_override_is_checked_against(tmp_path, capsys):
    # three_runs peaks at 0.05 m: a 0.04 m override flags it, nothing moves
    x, _ = three_runs()
    path = write_motion(tmp_path / 'a.dat', [x])
    assert pd.main(['play_dat', str(path), 'ladertanken', '--config', WAVEMAKERS,
                    '--max-m', '0.04']) == 1
    assert 'travel' in capsys.readouterr().out


def test_without_name_or_limits_is_an_error(tmp_path, capsys):
    with pytest.raises(SystemExit) as exit_info:
        dry_run(tmp_path, limits=())
    assert exit_info.value.code == 2
    assert 'give the rig name' in capsys.readouterr().err


def test_without_name_and_one_limit_missing_is_an_error(tmp_path):
    with pytest.raises(SystemExit):
        dry_run(tmp_path, limits=('--min-m', '-0.1', '--max-m', '0.1'))


def test_old_form_says_where_its_limits_came_from(tmp_path, capsys):
    assert dry_run(tmp_path) == 0
    assert 'limits from the command line: -0.10000..+0.10000 m, 0.5400 m/s' in \
        capsys.readouterr().out


def test_linear_drive_speed_from_the_yaml(tmp_path, capsys):
    # max_velocity_rpm 100 with the default factors: 600 m/s (rig_limits, TODO item 19)
    assert dry_run(tmp_path, limits=('lilletanken', '--config', WAVEMAKERS)) == 0
    assert '600.0000 m/s' in capsys.readouterr().out


def test_linear_drive_without_max_velocity_rpm_is_an_error(tmp_path, capsys):
    yaml_path = tmp_path / 'w.yaml'
    yaml_path.write_text('/wavemakers/t/controller:\n  ros__parameters:\n'
                         '    drive_name: indradrive\n    drive_motion: linear\n'
                         '    travel_minimum_m: 0.0\n    travel_maximum_m: 0.5\n')
    assert dry_run(tmp_path, limits=('t', '--config', str(yaml_path))) == 2
    assert 'max_velocity_rpm not set' in capsys.readouterr().err


def test_linear_drive_with_the_speed(tmp_path, capsys):
    assert dry_run(tmp_path, limits=('lilletanken', '--config', WAVEMAKERS,
                                     '--max-velocity-mps', '0.5')) == 0
    assert '--max-velocity-mps overridden' in capsys.readouterr().out


def test_unknown_name_is_an_error(tmp_path, capsys):
    assert dry_run(tmp_path, limits=('nosuchtank', '--config', WAVEMAKERS)) == 2
    assert 'ladertanken' in capsys.readouterr().err


def test_oscillator_upright_from_the_yaml(tmp_path, capsys):
    # three_runs relative to upright 0.1: 0.05..0.15 m, inside 0.015..0.185
    assert dry_run(tmp_path, limits=('sloshing', '--rig', 'oscillator',
                                     '--config', OSCILLATOR)) == 0
    out = capsys.readouterr().out
    assert 'upright +0.1000 m' in out
    assert 'namespace /oscillators/sloshing' in out
    assert out.count(' OK') == 3


def test_with_namespace():
    import rig_limits
    limits = rig_limits.load_limits('wavemaker', 'ladertanken', WAVEMAKERS)
    assert pd.with_namespace(['play_dat'], limits) == [
        'play_dat', '--ros-args', '-r', '__ns:=/wavemakers/ladertanken']
    explicit = ['play_dat', '--ros-args', '-r', '__ns:=/x']
    assert pd.with_namespace(explicit, limits) == explicit
    assert pd.with_namespace(['play_dat'], None) == ['play_dat']


@pytest.mark.parametrize('rig, name, config', [
    ('wavemaker', 'ladertanken', WAVEMAKERS),   # IndraDrive, angular
    ('oscillator', 'vertical', OSCILLATOR),     # IndraDrive, linear (drive_m_per_unit etc.)
    ('oscillator', 'sloshing', OSCILLATOR),     # LinMot
])
def test_limit_parameters_cover_what_rig_limits_reads(rig, name, config):
    # cross_check_limits asks the controller for LIMIT_PARAMETERS only; anything missing falls
    # back to rig_limits' defaults. On the vertical oscillator that gave "controller 3600 m/s"
    # (2026-11-10, drive_m_per_unit and drive_velocity_per_unit_per_s were not asked).
    import rig_limits
    block = rig_limits.read_block(rig, name, config)
    asked = {key: value for key, value in block.items() if key in pd.LIMIT_PARAMETERS}
    expected = rig_limits.limits_from_parameters(rig, name, block, 'yaml')
    actual = rig_limits.limits_from_parameters(rig, name, asked, 'controller')
    assert rig_limits.compare(expected, actual) == []


# ---------------------------------------------------------------- the record (TODO 59)

LIM = {'upright_m': 0.0, 'min_m': -0.1, 'max_m': 0.1, 'max_velocity_mps': 0.54}


def record_lines(path):
    return pathlib.Path(path).read_text().splitlines()


def test_record_header_and_goal_lines_before_close(tmp_path, monkeypatch):
    monkeypatch.setattr(pd.rig_limits, 'source_commit', lambda: 'abc1234')
    record = pd.PlayRecord(str(tmp_path / 'a.dat'), ['play_dat', 'a.dat', '--runs', '1'],
                           None, LIM)
    run = pd.Run(index=1, start_sample=0, values_m=np.zeros(3), positions_m=np.zeros(3),
                 gap_before_s=0.0, kind='regular')
    record.file_t0(1796200000.0)
    record.goal(run, 'sent', 1796200001.5)
    lines = record_lines(record.path)      # flushed: readable while play_dat still runs
    record.close()
    assert pathlib.Path(record.path).parent == tmp_path
    assert pathlib.Path(record.path).name.startswith('a_played_')
    assert lines[0].startswith('played ')
    assert 'command      play_dat a.dat --runs 1' in lines
    assert 'commit       abc1234' in lines
    assert 'namespace    -' in lines
    assert 'limits       upright +0.0000 m, -0.10000..+0.10000 m, 0.5400 m/s' in lines
    t0 = [line for line in lines if line.startswith('file t0 ')]
    assert len(t0) == 1 and t0[0].endswith('  1796200000.000')
    goals = [line for line in lines if line.startswith('run ')]
    assert len(goals) == 1
    assert goals[0].split()[:4] == ['run', '1', 'regular', 'sent']
    assert not any(line.startswith('WARNING') for line in lines)


def test_record_warns_first_about_local_changes(tmp_path, monkeypatch):
    monkeypatch.setattr(pd.rig_limits, 'source_commit', lambda: 'abc1234-dirty')
    record = pd.PlayRecord(str(tmp_path / 'a.dat'), ['play_dat', 'a.dat'], None, LIM)
    record.close()
    assert record_lines(record.path)[0].startswith('WARNING ')
    assert 'abc1234-dirty' in record_lines(record.path)[0]


def test_record_limits_are_rounded(tmp_path, monkeypatch):
    """The yaml's limits in degrees come out with float noise; the record rounds them."""
    monkeypatch.setattr(pd.rig_limits, 'source_commit', lambda: 'abc1234')
    noisy = {'upright_m': 1e-17, 'min_m': -0.11357500000000001, 'max_m': 0.11357500000000001,
             'max_velocity_mps': 0.59466666666666668}
    record = pd.PlayRecord(str(tmp_path / 'a.dat'), ['play_dat', 'a.dat'], None, noisy)
    record.close()
    assert 'limits       upright +0.0000 m, -0.11358..+0.11358 m, 0.5947 m/s' in \
        record_lines(record.path)


def test_two_records_in_one_second_get_two_files(tmp_path, monkeypatch):
    monkeypatch.setattr(pd.rig_limits, 'source_commit', lambda: 'abc1234')
    first = pd.PlayRecord(str(tmp_path / 'a.dat'), ['play_dat', 'a.dat'], None, LIM)
    second = pd.PlayRecord(str(tmp_path / 'a.dat'), ['play_dat', 'a.dat'], None, LIM)
    first.close()
    second.close()
    if first.path[:-len('.txt')] != second.path[:-len('-2.txt')]:
        pytest.skip('the second record started in the next second')
    assert second.path.endswith('-2.txt')


# ---------------------------------------------------------------- against fake_controller.py

FAKE = pathlib.Path(__file__).resolve().parent / 'fake_controller.py'
NAMESPACE = '/play_dat_test'


def short_file(tmp_path):
    """Two short regular runs, 1.5 s apart, with 0.5 s rest at each end: one .dat."""
    runs = [regular_run(0.5, 0.01, periods=2, ramp_periods=1),
            regular_run(0.5, 0.01, periods=2, ramp_periods=1)]
    return write_motion(tmp_path / 'a.dat', [join([0.5, runs[0], 1.5, runs[1], 0.5])])


@pytest.fixture
def fake_controller(tmp_path, monkeypatch):
    """Start fake_controller.py with the given flags; return (its log path, play_dat's argv)."""
    pytest.importorskip('rclpy')
    pytest.importorskip('rig_interfaces')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(100 + os.getpid() % 100))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('RCUTILS_LOGGING_BUFFERED_STREAM', '0')
    started = []

    def start(*flags):
        log_path = tmp_path / 'fake.log'
        env = dict(os.environ)
        # fake_controller imports rig_limits, installed next to it; here it is in src.
        env['PYTHONPATH'] = os.pathsep.join(
            [str(pathlib.Path(PLAY_DAT).resolve().parent), env.get('PYTHONPATH', '')])
        log = open(log_path, 'w')
        proc = subprocess.Popen(
            [sys.executable, str(FAKE), *flags, '--ros-args', '-r', f'__ns:={NAMESPACE}'],
            stdout=log, stderr=subprocess.STDOUT, env=env)
        started.append((proc, log))
        deadline = time.monotonic() + 10.0
        while 'Fake controller ready' not in log_path.read_text():
            assert proc.poll() is None, log_path.read_text()
            assert time.monotonic() < deadline, 'fake_controller did not start'
            time.sleep(0.05)
        return log_path

    yield start
    for proc, log in started:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        log.close()


def play_file(tmp_path, *extra):
    """Play short_file through main(); return the exit code and the record's lines."""
    path = short_file(tmp_path)
    code = pd.main(['play_dat', str(path), '--min-m', '-0.1', '--max-m', '0.1',
                    '--max-velocity-mps', '0.54', *extra,
                    '--ros-args', '-r', f'__ns:={NAMESPACE}'])
    records = list(tmp_path.glob('a_played_*.txt'))
    assert len(records) == 1
    return code, record_lines(records[0])


def goal_events(lines):
    """[(run index, event), ...] from the record's run lines."""
    return [(int(line.split()[1]), line.split()[3]) for line in lines if line.startswith('run ')]


def test_play_goes_upright_then_plays_and_records_every_goal(tmp_path, fake_controller):
    log_path = fake_controller()
    code, lines = play_file(tmp_path)
    assert code == 0
    # 66: the upright call came from play_dat, before the first goal.
    log = log_path.read_text()
    upright_at = log.index("requester 'play_dat'")
    assert upright_at < log.index('Accepted pregenerated goal')
    assert log.count('Accepted pregenerated goal') == 2
    # 59: the record says so too, in order.
    assert not any(line.startswith('upright upright') for line in lines)
    assert lines.index('upright at 0.0000 m') < lines.index(
        next(line for line in lines if line.startswith('file t0 ')))
    assert sum(line.startswith('file t0 ') for line in lines) == 1
    assert goal_events(lines) == [(0, 'sent'), (0, 'SUCCEEDED'), (1, 'sent'), (1, 'SUCCEEDED')]


def test_refused_upright_stops_before_any_goal(tmp_path, fake_controller):
    log_path = fake_controller('--refuse-upright')
    code, lines = play_file(tmp_path)
    assert code == 3
    assert 'Accepted' not in log_path.read_text()
    assert any(line.startswith('return_to_upright: status 2: ') for line in lines)
    assert goal_events(lines) == []
    assert not any(line.startswith('file t0 ') for line in lines)


def test_ctrl_c_keeps_what_was_recorded(tmp_path, fake_controller, monkeypatch):
    fake_controller()
    goal = pd.PlayRecord.goal

    def interrupted(self, run, event, wall_s):
        if run.index == 0 and event == 'SUCCEEDED':
            raise KeyboardInterrupt  # as if Ctrl-C came while run 0 was ending
        goal(self, run, event, wall_s)

    monkeypatch.setattr(pd.PlayRecord, 'goal', interrupted)
    code, lines = play_file(tmp_path)
    assert code == 130
    assert goal_events(lines) == [(0, 'sent'), (0, 'CTRL-C')]
