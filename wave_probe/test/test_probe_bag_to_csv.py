"""
Tests for src/probe_bag_to_csv.py.

The grid, rate, resampling, gap and record tests need no ROS. The bag tests write mcap bags with
rosbag2_py: 20 Hz stamps with 0.5 ms scatter around a 1.0 s sine of 10 mm, and skip without
rosbag2_py or wave_probe_interfaces.

    cd ~/ros_ws && source install/setup.bash   # wave_probe_interfaces
    cd src/hydrolab_rigs
    python3 -m pytest wave_probe/test/test_probe_bag_to_csv.py -v
"""

import importlib.util
import pathlib
import sys
from types import SimpleNamespace

import numpy as np
import pytest

SRC = pathlib.Path(__file__).resolve().parents[1] / 'src'
RIG_CONTROLLER_SRC = pathlib.Path(__file__).resolve().parents[2] / 'rig_controller' / 'src'
sys.path.insert(0, str(SRC))
import probe_bag_to_csv as probe_export  # noqa: E402, I100

PROBE_HZ = 20.0
SCATTER_S = 0.0005
PERIOD_S = 1.0
AMPLITUDE_M = 0.010
ZERO_M = 0.5000
BAG_START_S = 1_764_669_300.0   # 2025-12-02 10:55 UTC: a realistic epoch time


def load_rig_controller(name: str):
    """Import a module from rig_controller/src (play_dat imports rig_limits from there)."""
    sys.path.insert(0, str(RIG_CONTROLLER_SRC))
    spec = importlib.util.spec_from_file_location(name, RIG_CONTROLLER_SRC / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def probe_stamps(n_samples: int, start_s: float = BAG_START_S, hz: float = PROBE_HZ,
                 scatter_s: float = SCATTER_S, seed: int = 1) -> np.ndarray:
    """Return n_samples stamps at hz from start_s, each moved up to scatter_s either way."""
    generator = np.random.default_rng(seed)
    return (start_s + np.arange(n_samples) / hz
            + generator.uniform(-scatter_s, scatter_s, n_samples))


def sine(t_s: np.ndarray, phase_zero_s: float) -> np.ndarray:
    """Return the test wave: AMPLITUDE_M, PERIOD_S, rising through 0 at phase_zero_s."""
    return AMPLITUDE_M * np.sin(2 * np.pi * (t_s - phase_zero_s) / PERIOD_S)


# ---------------------------------------------------------------- to_grid

def test_grid_starts_at_start_exactly():
    stamps_s = probe_stamps(100)
    start_s = BAG_START_S + 0.3
    # eta equal to the time since BAG_START_S, so the interpolated value is the grid time
    # (to 1 µs: an epoch time in a float64 resolves about 0.2 µs).
    eta_grid, gap = probe_export.to_grid(stamps_s, stamps_s - BAG_START_S, start_s)
    assert eta_grid[0] == pytest.approx(0.3, abs=1e-6)
    assert np.diff(eta_grid) == pytest.approx(1 / PROBE_HZ, abs=1e-6)
    assert not gap.any()


def test_grid_half_a_step_off_with_scatter_has_no_gaps():
    stamps_s = probe_stamps(400, scatter_s=0.0008)
    eta_grid, gap = probe_export.to_grid(stamps_s, sine(stamps_s, BAG_START_S),
                                         BAG_START_S + 0.5 / PROBE_HZ)
    assert len(eta_grid) == 399
    assert not gap.any()


@pytest.mark.parametrize('grid_offset_steps', [0.0, 0.5])
def test_one_missing_sample_is_at_most_one_gap_point(grid_offset_steps):
    stamps_s = probe_stamps(200)
    keep = np.ones(200, dtype=bool)
    keep[100] = False
    _, gap = probe_export.to_grid(stamps_s[keep], sine(stamps_s[keep], BAG_START_S),
                                  BAG_START_S + grid_offset_steps / PROBE_HZ)
    assert gap.sum() <= 1


@pytest.mark.parametrize('grid_offset_steps', [0.0, 0.5])
def test_three_missing_samples_are_at_least_two_gap_points(grid_offset_steps):
    stamps_s = probe_stamps(200)
    keep = np.ones(200, dtype=bool)
    keep[100:103] = False
    _, gap = probe_export.to_grid(stamps_s[keep], sine(stamps_s[keep], BAG_START_S),
                                  BAG_START_S + grid_offset_steps / PROBE_HZ)
    assert gap.sum() >= 2


def test_nan_samples_count_as_missing():
    stamps_s = probe_stamps(200)
    eta_m = sine(stamps_s, BAG_START_S)
    keep = np.ones(200, dtype=bool)
    keep[100:103] = False
    eta_with_nan = eta_m.copy()
    eta_with_nan[100:103] = np.nan

    missing_grid, missing_gap = probe_export.to_grid(stamps_s[keep], eta_m[keep], BAG_START_S)
    nan_grid, nan_gap = probe_export.to_grid(stamps_s, eta_with_nan, BAG_START_S)
    assert np.array_equal(nan_gap, missing_gap)
    assert np.array_equal(nan_grid, missing_grid)
    assert np.isfinite(nan_grid).all()


def test_grid_refuses_fewer_than_two_valid_samples():
    stamps_s = probe_stamps(10)
    eta_m = np.full(10, np.nan)
    eta_m[3] = 0.0
    with pytest.raises(probe_export.Refused):
        probe_export.to_grid(stamps_s, eta_m, BAG_START_S)


# ---------------------------------------------------------------- check_rate

def test_rate_of_20_hz_passes():
    assert probe_export.check_rate(probe_stamps(100)) == pytest.approx(0.05, abs=0.001)


def test_rate_of_25_hz_is_refused():
    with pytest.raises(probe_export.Refused, match='40.0 ms'):
        probe_export.check_rate(probe_stamps(100, hz=25.0))


def test_rate_needs_two_samples():
    with pytest.raises(probe_export.Refused):
        probe_export.check_rate(probe_stamps(1))


# ---------------------------------------------------------------- resample

def test_resample_20_to_50_hz_keeps_amplitude_and_phase():
    t_in_s = np.arange(1200) / 20.0
    one_hz_sine = np.sin(2 * np.pi * t_in_s)
    resampled = probe_export.resample(one_hz_sine, 20.0, 50.0)
    t_out_s = np.arange(len(resampled)) / 50.0
    assert len(resampled) == 3000

    middle = (t_out_s > 5) & (t_out_s < 55)
    # Least squares fit of a sin + b cos: amplitude sqrt(a² + b²), phase atan2(b, a).
    basis = np.column_stack([np.sin(2 * np.pi * t_out_s[middle]),
                             np.cos(2 * np.pi * t_out_s[middle])])
    (sin_part, cos_part), *_ = np.linalg.lstsq(basis, resampled[middle], rcond=None)
    assert np.hypot(sin_part, cos_part) == pytest.approx(1.0, rel=0.005)
    phase_s = np.arctan2(cos_part, sin_part) / (2 * np.pi)
    assert abs(phase_s) < 0.001


def test_resample_same_rate_returns_a_copy_of_the_input():
    values = np.arange(10.0)
    resampled = probe_export.resample(values, 20.0, 20.0)
    assert np.array_equal(resampled, values)
    assert resampled is not values


def test_resample_refuses_a_rate_without_a_simple_ratio():
    with pytest.raises(probe_export.BadInput):
        probe_export.resample(np.zeros(100), 20.0, 20.0 * np.pi)


# ---------------------------------------------------------------- longest_gap

def test_longest_gap_without_gaps():
    assert probe_export.longest_gap(np.zeros(50, dtype=bool), PROBE_HZ) == (0.0, 0.0)


def test_longest_gap_picks_the_longer_of_two_runs():
    gap = np.zeros(100, dtype=bool)
    gap[10:13] = True
    gap[40:48] = True
    length_s, start_s = probe_export.longest_gap(gap, PROBE_HZ)
    assert length_s == pytest.approx(8 / PROBE_HZ)
    assert start_s == pytest.approx(40 / PROBE_HZ)


def test_longest_gap_at_the_end():
    gap = np.zeros(100, dtype=bool)
    gap[95:] = True
    assert probe_export.longest_gap(gap, PROBE_HZ) == pytest.approx((5 / PROBE_HZ, 95 / PROBE_HZ))


# ---------------------------------------------------------------- read_played

def write_record(tmp_path, t0_count: int = 1, t0_s: float = BAG_START_S + 2.0,
                 events: tuple = ()) -> str:
    """Write play_dat's record with the real PlayRecord; events are (index, event, wall_s)."""
    play_dat = load_rig_controller('play_dat')
    limits = {'upright_m': 0.0, 'min_m': -0.2, 'max_m': 0.2, 'max_velocity_mps': 0.5}
    record = play_dat.PlayRecord(str(tmp_path / 'check5.dat'), ['play_dat', 'check5.dat'],
                                 None, limits)
    for _ in range(t0_count):
        record.file_t0(t0_s)
    for index, event, wall_s in events:
        record.goal(SimpleNamespace(index=index, kind='regular'), event, wall_s)
    record.close()
    return record.path


def test_read_played_returns_t0_and_the_last_end(tmp_path):
    t0_s = BAG_START_S + 2.0
    path = write_record(tmp_path, t0_s=t0_s, events=(
        (1, 'sent', t0_s), (1, 'succeeded', t0_s + 30.0),
        (2, 'sent', t0_s + 40.0), (2, 'aborted', t0_s + 55.5)))
    file_t0_s, last_end_s = probe_export.read_played(path)
    assert file_t0_s == pytest.approx(t0_s, abs=0.001)
    assert last_end_s == pytest.approx(t0_s + 55.5, abs=0.001)


def test_read_played_without_an_end(tmp_path):
    t0_s = BAG_START_S + 2.0
    path = write_record(tmp_path, t0_s=t0_s, events=((1, 'sent', t0_s),))
    assert probe_export.read_played(path) == (pytest.approx(t0_s, abs=0.001), None)


@pytest.mark.parametrize('t0_count', [0, 2])
def test_read_played_needs_exactly_one_t0_line(tmp_path, t0_count):
    path = write_record(tmp_path, t0_count=t0_count)
    with pytest.raises(probe_export.BadInput, match=f'{t0_count} "file t0" lines'):
        probe_export.read_played(path)


def test_read_played_missing_file(tmp_path):
    with pytest.raises(probe_export.BadInput):
        probe_export.read_played(str(tmp_path / 'nothing.txt'))


# ---------------------------------------------------------------- main with a bag

@pytest.fixture
def ros():
    """Skip without rosbag2_py or wave_probe_interfaces; return what writing a bag needs."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    elevation_msgs = pytest.importorskip('wave_probe_interfaces.msg')
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Range
    return SimpleNamespace(rosbag2_py=rosbag2_py, SurfaceElevation=elevation_msgs.SurfaceElevation,
                           Range=Range, serialize_message=serialize_message)


def set_stamp(message, stamp_s: float):
    stamp_ns = int(round(stamp_s * 1e9))
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000


def write_bag(ros, folder: pathlib.Path, stamps_s: np.ndarray, eta_m: np.ndarray,
              topics: tuple = ('/wavemakers/ladertanken/surface_elevation',),
              zero_m: np.ndarray | None = None) -> pathlib.Path:
    """
    Write an mcap bag: eta_m on each elevation topic and, with zero_m, probe_range alongside.

    probe_range carries zero - eta on the same stamps (nan eta: an invalid range of 0).
    """
    writer = ros.rosbag2_py.SequentialWriter()
    # rosbag2 calls the bag's location a uri: here the folder it creates
    writer.open(ros.rosbag2_py.StorageOptions(uri=str(folder), storage_id='mcap'),
                ros.rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topic_types = {topic: 'wave_probe_interfaces/msg/SurfaceElevation' for topic in topics}
    range_topic = topics[0].rsplit('/', 1)[0] + '/probe_range'
    if zero_m is not None:
        topic_types[range_topic] = 'sensor_msgs/msg/Range'
    for topic_id, (topic, topic_type) in enumerate(topic_types.items()):
        writer.create_topic(ros.rosbag2_py.TopicMetadata(
            id=topic_id, name=topic, type=topic_type, serialization_format='cdr'))

    for index, (stamp_s, elevation_m) in enumerate(zip(stamps_s, eta_m)):
        received_ns = int(round((stamp_s + 0.002) * 1e9))
        if zero_m is not None:
            range_message = ros.Range(min_range=0.02, max_range=4.0)
            set_stamp(range_message, stamp_s)
            range_message.range = (0.0 if np.isnan(elevation_m)
                                   else float(zero_m[index] - elevation_m))
            writer.write(range_topic, ros.serialize_message(range_message), received_ns)
        for topic in topics:
            elevation_message = ros.SurfaceElevation(surface_elevation=float(elevation_m))
            set_stamp(elevation_message, stamp_s)
            writer.write(topic, ros.serialize_message(elevation_message), received_ns)
    del writer   # closes the bag and writes metadata.yaml
    return folder


def sine_bag(ros, tmp_path, seconds: float = 60.0, start_s: float = BAG_START_S,
             nan_share: float = 0.0, **bag_options) -> pathlib.Path:
    """Write a bag of the test sine, phase zero at start_s, with nan_share of eta as nan."""
    stamps_s = probe_stamps(int(seconds * PROBE_HZ), start_s=start_s)
    eta_m = sine(stamps_s, start_s)
    if nan_share:
        generator = np.random.default_rng(2)
        nan_count = int(round(nan_share * len(eta_m)))
        eta_m[generator.choice(np.arange(1, len(eta_m) - 1), nan_count, replace=False)] = np.nan
    return write_bag(ros, tmp_path / 'probe_bag', stamps_s, eta_m, **bag_options)


def read_output(path: pathlib.Path) -> tuple[list[str], np.ndarray]:
    lines = path.read_text().splitlines()
    return lines, np.loadtxt(path, delimiter=',', skiprows=1)


def test_csv_is_what_transfer_function_reads(ros, tmp_path, capsys):
    bag = sine_bag(ros, tmp_path)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output)]) == 0
    assert 'no gaps' in capsys.readouterr().out

    lines, table = read_output(output)
    assert lines[0] == 'time_s,eta_m'
    assert np.diff(table[:, 0]) == pytest.approx(0.02, abs=1e-9)
    assert np.isfinite(table).all()

    transfer_function = load_rig_controller('transfer_function')
    step_s, channels, file_time_s = transfer_function.read_csv(str(output), lines)
    assert step_s == pytest.approx(0.02)
    assert list(channels) == ['eta_m']
    assert file_time_s is None                  # no --played: the record keeps its own time


def test_played_csv_is_on_the_file_time_for_transfer_function(ros, tmp_path):
    t0_s = BAG_START_S + 12.3
    bag = sine_bag(ros, tmp_path)
    record = write_record(tmp_path, t0_s=t0_s)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output), '--played', record]) == 0

    lines, _ = read_output(output)
    transfer_function = load_rig_controller('transfer_function')
    step_s, channels, file_time_s = transfer_function.read_csv(str(output), lines)
    assert step_s == pytest.approx(0.02)
    assert list(channels) == ['eta_m']
    assert file_time_s == pytest.approx(-12.0)


def test_csv_keeps_the_sine_and_puts_time_0_on_the_first_sample(ros, tmp_path):
    bag = sine_bag(ros, tmp_path)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output)]) == 0
    _, table = read_output(output)
    time_s, eta_m = table[:, 0], table[:, 1]

    first_stamp_s = probe_stamps(1)[0]     # the same seed as the bag, so its first stamp
    middle = (time_s > 2) & (time_s < 55)
    expected_m = sine(time_s[middle] + first_stamp_s, BAG_START_S)
    assert np.abs(eta_m[middle] - expected_m).max() < 0.0003


def test_five_percent_nan_passes_and_prints_the_share(ros, tmp_path, capsys):
    bag = sine_bag(ros, tmp_path, nan_share=0.05)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output)]) == 0
    printed = capsys.readouterr().out
    share_percent = float(printed.split('gaps         ')[1].split(' %')[0])
    assert 3.0 < share_percent < 6.0
    assert np.isfinite(read_output(output)[1]).all()


def test_fifteen_percent_nan_is_refused_without_a_file(ros, tmp_path, capsys):
    bag = sine_bag(ros, tmp_path, nan_share=0.15)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output)]) == 1
    assert 'refused' in capsys.readouterr().err
    assert not output.exists()


def test_played_puts_time_0_on_the_file_t0(ros, tmp_path):
    t0_s = BAG_START_S + 2.5    # not 2.0: the first stamp's scatter would make that 1.9995 s
    bag = sine_bag(ros, tmp_path, start_s=BAG_START_S)
    record = write_record(tmp_path, t0_s=t0_s, events=((1, 'sent', t0_s),
                                                       (1, 'succeeded', t0_s + 50.0)))
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output), '--played', record]) == 0
    lines, table = read_output(output)

    # The bag's whole 2 s before t0 are kept: the sample stamped t0 + 10 s lands on row 600.
    assert lines[0] == 'file_time_s,eta_m'
    assert table[0, 0] == pytest.approx(-2.0)
    assert table[600, 0] == pytest.approx(10.0)
    middle = (table[:, 0] > 2) & (table[:, 0] < 50)
    expected_m = sine(table[middle, 0] + t0_s, BAG_START_S)
    assert np.abs(table[middle, 1] - expected_m).max() < 0.0003


def test_played_warns_when_the_bag_ends_before_the_last_goal(ros, tmp_path, capsys):
    t0_s = BAG_START_S + 2.0
    bag = sine_bag(ros, tmp_path, seconds=30.0)
    record = write_record(tmp_path, t0_s=t0_s, events=((1, 'sent', t0_s),
                                                       (1, 'succeeded', t0_s + 40.0)))
    assert probe_export.main([str(bag), '-o', str(tmp_path / 'probe.csv'),
                              '--played', record]) == 0
    assert 'before the last goal ended' in capsys.readouterr().out


def test_bag_starting_after_the_file_is_refused(ros, tmp_path, capsys):
    t0_s = BAG_START_S - 1.0
    bag = sine_bag(ros, tmp_path)
    record = write_record(tmp_path, t0_s=t0_s)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output), '--played', record]) == 1
    assert 'start ros2 bag record before play_dat' in capsys.readouterr().err
    assert not output.exists()


def test_bag_without_metadata_and_the_mcap_file_read_the_same(ros, tmp_path):
    bag = sine_bag(ros, tmp_path)
    with_metadata = tmp_path / 'with_metadata.csv'
    assert probe_export.main([str(bag), '-o', str(with_metadata)]) == 0

    (bag / 'metadata.yaml').unlink()
    without_metadata = tmp_path / 'without_metadata.csv'
    assert probe_export.main([str(bag), '-o', str(without_metadata)]) == 0
    (mcap_file,) = bag.glob('*.mcap')
    from_mcap_file = tmp_path / 'from_mcap_file.csv'
    assert probe_export.main([str(mcap_file), '-o', str(from_mcap_file)]) == 0

    expected = with_metadata.read_text()
    assert without_metadata.read_text() == expected
    assert from_mcap_file.read_text() == expected


def test_not_a_bag_is_bad_input(tmp_path, capsys):
    assert probe_export.main([str(tmp_path), '-o', str(tmp_path / 'probe.csv')]) == 2
    assert 'no metadata.yaml and no .mcap file' in capsys.readouterr().err


def test_two_elevation_topics_need_topic(ros, tmp_path, capsys):
    topics = ('/wavemakers/ladertanken/surface_elevation',
              '/wavemakers/oscillator/surface_elevation')
    bag = sine_bag(ros, tmp_path, topics=topics)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output)]) == 2
    error = capsys.readouterr().err
    assert topics[0] in error and topics[1] in error
    assert not output.exists()

    assert probe_export.main([str(bag), '-o', str(output), '--topic', topics[1]]) == 0
    assert topics[1] in capsys.readouterr().out


def test_steady_zero_is_printed(ros, tmp_path, capsys):
    bag = sine_bag(ros, tmp_path, zero_m=np.full(1200, ZERO_M))
    assert probe_export.main([str(bag), '-o', str(tmp_path / 'probe.csv')]) == 0
    printed = capsys.readouterr().out
    assert f'zero         {ZERO_M:.4f} m' in printed
    assert 'zero changed' not in printed


def test_zero_jump_warns(ros, tmp_path, capsys):
    zero_m = np.full(1200, ZERO_M)
    zero_m[600:] += 0.005
    bag = sine_bag(ros, tmp_path, zero_m=zero_m)
    assert probe_export.main([str(bag), '-o', str(tmp_path / 'probe.csv')]) == 0
    printed = capsys.readouterr().out
    assert 'warning: the zero changed in the bag: 30.0 s (0.5000 -> 0.5050 m)' in printed


def test_bag_without_probe_range_says_so(ros, tmp_path, capsys):
    bag = sine_bag(ros, tmp_path)
    assert probe_export.main([str(bag), '-o', str(tmp_path / 'probe.csv')]) == 0
    assert 'zero         no probe_range in the bag' in capsys.readouterr().out


# ---------------------------------------------------------------- the bag before file t0 (69)

def test_bag_before_t0_is_kept_from_a_whole_second(ros, tmp_path, capsys):
    """2026-12-03: the bag starts 12.3 s before file t0; 12 s of it is kept, 0 is a row."""
    t0_s = BAG_START_S + 12.3
    bag = sine_bag(ros, tmp_path)
    record = write_record(tmp_path, t0_s=t0_s)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output), '--played', record]) == 0
    assert 'before 0     12 s of the bag kept' in capsys.readouterr().out

    lines, table = read_output(output)
    time_s, eta_m = table[:, 0], table[:, 1]
    assert lines[0] == 'file_time_s,eta_m'
    assert time_s[0] == pytest.approx(-12.0)
    assert time_s[600] == 0.0                   # written as 0.0000: a row on file t0
    assert np.diff(time_s) == pytest.approx(0.02, abs=1e-9)
    inside = (time_s > -10) & (time_s < 45)     # the sine's phase on the file's time
    expected_m = sine(time_s[inside] + t0_s, BAG_START_S)
    assert np.abs(eta_m[inside] - expected_m).max() < 0.0003


def test_bag_starting_at_t0_keeps_nothing_before(ros, tmp_path, capsys):
    """The bag's first stamp just after t0, within half a sample: time 0 is the first row."""
    t0_s = BAG_START_S - 0.01
    bag = sine_bag(ros, tmp_path)
    record = write_record(tmp_path, t0_s=t0_s)
    output = tmp_path / 'probe.csv'
    assert probe_export.main([str(bag), '-o', str(output), '--played', record]) == 0
    assert 'before 0' not in capsys.readouterr().out
    lines, table = read_output(output)
    assert lines[0] == 'file_time_s,eta_m'
    assert table[0, 0] == 0.0


def test_gap_and_zero_change_are_reported_after_t0(ros, tmp_path, capsys):
    """At the bag's 30 s and 35 s: 17.7 s and 22.7 s after file t0, not after the grid's start."""
    t0_s = BAG_START_S + 12.3
    stamps_s = probe_stamps(1200)
    zero_m = np.full(1200, ZERO_M)
    zero_m[700:] += 0.005
    keep = np.ones(1200, dtype=bool)
    keep[600:625] = False                       # 1.25 s missing: reported as the longest gap
    bag = write_bag(ros, tmp_path / 'probe_bag', stamps_s[keep],
                    sine(stamps_s[keep], BAG_START_S), zero_m=zero_m[keep])
    record = write_record(tmp_path, t0_s=t0_s)
    assert probe_export.main([str(bag), '-o', str(tmp_path / 'probe.csv'),
                              '--played', record]) == 0
    printed = capsys.readouterr().out
    gap_at_s = float(printed.split('longest ')[1].split(' s at ')[1].split(' s')[0])
    assert gap_at_s == pytest.approx(30.0 - 12.3, abs=0.1)
    assert 'the zero changed in the bag: 22.7 s (0.5000 -> 0.5050 m)' in printed
