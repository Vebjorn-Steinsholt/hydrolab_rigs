#!/usr/bin/env python3
"""
Export the probe's surface elevation from a bag as a CSV that transfer_function reads.

The node's stamps (when the sound reached the water, on the RPi4's clock) are put on a uniform
20 Hz grid, gaps are filled by interpolation and counted, and the result is resampled to the
motion file's rate. With --played (play_dat's record), time 0 is the file's time 0, in a
file_time_s column; the bag before it is kept at negative times.

    probe_bag_to_csv check5_probe -o probe.csv --played check5_played_20261202-101503.txt

Exit codes: 0 written, 1 refused (gaps, late start, rate), 2 bad input.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime
from fractions import Fraction
import pathlib
import sys

import numpy as np
from scipy import signal

PROBE_FREQUENCY_HZ = 20  # Hz, the probe's sample rate
GAP_S = 0.030                 # no finite sample this close to a grid point: a gap
RATE_TOLERANCE = 0.02         # the median stamp step may differ this much from 1 / PROBE_HZ
MAX_GAP_SHARE = 0.10          # check 3's limit
LONG_GAP_S = 1.0              # report a gap this long even below MAX_GAP_SHARE
ZERO_SPREAD_M = 0.0005        # warn when eta + range moves more than this in one bag
ELEVATION_TYPE = 'wave_probe_interfaces/msg/SurfaceElevation'
RANGE_TYPE = 'sensor_msgs/msg/Range'
LEAD_STEP_S = 1.0             # the bag before file t0 is kept in whole seconds (TODO 69)
FILE_TIME_COLUMN = 'file_time_s'   # the time column with --played; transfer_function reads it


class Refused(Exception):
    """The bag was read, but the result would mislead (exit 1)."""


class BadInput(Exception):
    """No bag, no topic, or an unreadable record (exit 2)."""


@dataclass
class Probe:
    topic: str
    t_s: np.ndarray           # header.stamp, s since the epoch, sorted
    eta_m: np.ndarray         # nan where the echo was invalid
    zero_t_s: np.ndarray      # stamps where eta and a valid range pair up
    zero_m: np.ndarray        # eta + range there: the zero in use
    duplicates: int = 0


# ---------------------------------------------------------------- the bag

def bag_locations(path: str) -> list[tuple[str, str]]:
    """
    Return (location, storage_id) for each part of the bag to open.

    The folder itself when it has metadata.yaml (rosbag2 then finds the storage); otherwise
    each .mcap file in it, or the one .mcap file given, opened as 'mcap'.
    """
    bag_path = pathlib.Path(path)
    if bag_path.is_dir() and (bag_path / 'metadata.yaml').exists():
        return [(str(bag_path), '')]
    if bag_path.is_dir():
        mcap_files = sorted(bag_path.glob('*.mcap'))
    elif bag_path.suffix == '.mcap':
        mcap_files = [bag_path]
    else:
        mcap_files = []
    if not mcap_files:
        raise BadInput(f'{path}: no metadata.yaml and no .mcap file')
    return [(str(mcap_file), 'mcap') for mcap_file in mcap_files]


def select_topic(types: dict[str, str], topic: str | None) -> str:
    """Return the surface elevation topic: the one given, or the only one of its type."""
    if topic is not None:
        if types.get(topic) != ELEVATION_TYPE:
            raise BadInput(f'{topic}: not a {ELEVATION_TYPE} topic in the bag; it has '
                           f'{", ".join(sorted(types))}')
        return topic
    found = sorted(name for name, kind in types.items() if kind == ELEVATION_TYPE)
    if not found:
        hint = (' (only probe_range: the zero was never set)'
                if RANGE_TYPE in types.values() else '')
        raise BadInput(f'no {ELEVATION_TYPE} topic in the bag{hint}; it has '
                       f'{", ".join(sorted(types)) or "nothing"}')
    if len(found) > 1:
        raise BadInput(f'more than one surface elevation topic ({", ".join(found)}); '
                       'give --topic')
    return found[0]


def read_bag(path: str, topic: str | None = None) -> Probe:
    """Read the elevation (and probe_range in the same namespace, for the zero) from a bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    readers, types = [], {}
    for location, storage_id in bag_locations(path):
        reader = rosbag2_py.SequentialReader()
        # rosbag2 calls the location a uri: the folder or the file
        reader.open(rosbag2_py.StorageOptions(uri=location, storage_id=storage_id),
                    rosbag2_py.ConverterOptions('', ''))
        types.update({info.name: info.type for info in reader.get_all_topics_and_types()})
        readers.append(reader)
    topic = select_topic(types, topic)
    range_topic = topic.rsplit('/', 1)[0] + '/probe_range'
    wanted = [topic] + ([range_topic] if types.get(range_topic) == RANGE_TYPE else [])

    stamps_ns, elevations_m, range_at_stamp = [], [], {}
    for reader in readers:
        reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
        while reader.has_next():
            name, serialized, _ = reader.read_next()
            msg = deserialize_message(serialized, get_message(types[name]))
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if name == topic:
                stamps_ns.append(stamp_ns)
                elevations_m.append(msg.surface_elevation)
            elif msg.min_range <= msg.range <= msg.max_range:
                range_at_stamp[stamp_ns] = msg.range
    if not stamps_ns:
        raise BadInput(f'{topic}: no messages in the bag')

    # Sorted by stamp; of exact duplocate stamps the first is kept.
    stamp_ns, first_index = np.unique(np.array(stamps_ns, dtype=np.int64), return_index=True)
    eta = np.array(elevations_m, dtype=np.float64)[first_index]
    duplicates = len(elevations_m) - len(first_index)
    # eta + range on the same stamp is the zero the node used for that sample.
    zero_pairs = [(stamp, elevation + range_at_stamp[stamp])
                  for stamp, elevation in zip(stamp_ns.tolist(), eta)
                  if stamp in range_at_stamp and np.isfinite(elevation)]
    zero_stamp_ns = np.array([stamp for stamp, _ in zero_pairs], dtype=float)
    zero_m = np.array([zero for _, zero in zero_pairs], dtype=float)
    return Probe(topic, stamp_ns * 1e-9, eta, zero_stamp_ns * 1e-9, zero_m, duplicates)


# ---------------------------------------------------------------- play_dat's record

def read_played(path: str) -> tuple[float, float | None]:
    """
    Return (file t0, end of the last goal) in s since the epoch from play_dat's record.

    The end is None when no goal ended (Ctrl-C before the first result).
    """
    try:
        lines = pathlib.Path(path).read_text().splitlines()
    except OSError as error:
        raise BadInput(f'{path}: {error.strerror}') from error
    t0_lines = [line for line in lines if line.startswith('file t0 ')]
    if len(t0_lines) != 1:
        raise BadInput(f'{path}: {len(t0_lines)} "file t0" lines, not 1 (did a goal start?)')
    try:
        t0_s = float(t0_lines[0].split()[-1])
    except ValueError as error:
        raise BadInput(f'{path}: unreadable "file t0" line: {t0_lines[0]}') from error
    ends = [datetime.fromisoformat(line.split()[-1]).timestamp()
            for line in lines if line.startswith('run ') and line.split()[3] != 'sent']
    return t0_s, max(ends) if ends else None


# ---------------------------------------------------------------- the signal

def check_rate(t_s: np.ndarray, hz: float = PROBE_FREQUENCY_HZ) -> float:
    """Return the median stamp step; refuse one that is not 1 / hz within RATE_TOLERANCE."""
    if len(t_s) < 2:
        raise Refused('fewer than 2 samples')
    median_step_s = float(np.median(np.diff(t_s)))
    if abs(median_step_s * hz - 1) > RATE_TOLERANCE:
        raise Refused(f'median stamp step {median_step_s * 1000:.1f} ms, not '
                      f'{1000 / hz:.0f} ms: is the firmware at another rate?')
    return median_step_s


def to_grid(t_s: np.ndarray, eta_m: np.ndarray, start_s: float, hz: float = PROBE_FREQUENCY_HZ,
            gap_s: float = GAP_S) -> tuple[np.ndarray, np.ndarray]:
    """
    Return eta on start_s + k / hz up to the last finite sample, and where that is a gap.

    Interpolated linearly over the finite samples; a grid point with no finite sample within
    gap_s is a gap (its value is still interpolated, so the series has no nan).
    """
    valid = np.isfinite(eta_m)
    t_valid, eta_valid = t_s[valid], eta_m[valid]
    if len(t_valid) < 2:
        raise Refused('fewer than 2 valid samples')
    n_points = int(np.floor((t_valid[-1] - start_s) * hz+1e-9)) + 1
    if n_points < 2:
        raise Refused('no valid samples after time 0')
    grid_s = start_s + np.arange(n_points) / hz
    # The valid samples just after and just before each grid point.
    after = np.clip(np.searchsorted(t_valid, grid_s), 1, len(t_valid) - 1)
    nearest_s = np.minimum(np.abs(t_valid[after] - grid_s),
                           np.abs(t_valid[after - 1] - grid_s))
    return np.interp(grid_s, t_valid, eta_valid), nearest_s > gap_s


def resample(y: np.ndarray, from_hz: float, to_hz: float) -> np.ndarray:
    """Resample band-limited; output sample j is at j / to_hz from input sample 0."""
    if from_hz == to_hz:
        return y.copy()
    ratio = Fraction(to_hz / from_hz).limit_denominator(100)
    if abs(float(ratio) - to_hz / from_hz) > 1e-9:
        raise BadInput(f'{to_hz:g} Hz is not a simple ratio of {from_hz:g} Hz')
    return signal.resample_poly(y, ratio.numerator, ratio.denominator, padtype='line')


def longest_gap(gap: np.ndarray, hz: float) -> tuple[float, float]:
    """Return (length, start) in s of the longest run of gap points; (0, 0) without one."""
    if not np.any(gap):
        return 0.0, 0.0
    changes = np.diff(np.concatenate([[0], gap.astype(int), [0]]))  # +1 a gap starts, -1 ends
    starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)
    longest = int(np.argmax(ends - starts))
    return (ends[longest] - starts[longest]) / hz, starts[longest] / hz


def wall(t_s: float) -> str:
    """Return the epoch time t_s as local ISO 8601 with milliseconds."""
    return datetime.fromtimestamp(t_s).astimezone().isoformat(timespec='milliseconds')


# ---------------------------------------------------------------- command line

def export(args) -> int:
    """Read, check, grid, resample and write; print a summary. Raise Refused or BadInput."""
    probe = read_bag(args.bag, args.topic)
    step_s = check_rate(probe.t_s)
    valid = np.isfinite(probe.eta_m)
    if not valid.any():
        raise Refused(f'{probe.topic}: every sample is nan')
    first_s = float(probe.t_s[valid][0])

    if args.played:
        t0_s, last_end_s = read_played(args.played)
        if first_s > t0_s + 0.5 / PROBE_FREQUENCY_HZ:
            raise Refused(f'the bag starts {first_s - t0_s:.1f} s after the file; start '
                          'ros2 bag record before play_dat')
        lead_s = max(0.0, np.floor((t0_s - first_s) / LEAD_STEP_S) * LEAD_STEP_S)
        origin_s, start_s = t0_s, t0_s - lead_s
        time_column, origin = FILE_TIME_COLUMN, f'file t0 of {pathlib.Path(args.played).name}'
        if last_end_s is not None and probe.t_s[-1] < last_end_s:
            print(f'warning: the bag ends {last_end_s - probe.t_s[-1]:.1f} s before the last '
                  f'goal ended (at {probe.t_s[-1] - t0_s:.1f} s on the file)')
    else:
        origin_s = start_s = first_s
        lead_s, time_column = 0.0, 'time_s'
        origin = 'the first sample (no --played; find --offset-s by hand)'
    eta_grid, gap = to_grid(probe.t_s, probe.eta_m, start_s)
    share = float(gap.mean())
    long_s, long_at_s = longest_gap(gap, PROBE_FREQUENCY_HZ)
    long_at_s -= lead_s
    gap_text = (f'{100 * share:.2f} % gaps, longest {long_s:.2f} s at {long_at_s:.1f} s'
                if gap.any() else 'no gaps')
    if share > args.max_gap_share:
        raise Refused(f'{gap_text}: more than {100 * args.max_gap_share:.0f} %')
    if long_s >= LONG_GAP_S:
        print(f'warning: a gap of {long_s:.2f} s at {long_at_s:.1f} s (interpolated straight '
              'across)')

    zero_text = 'no probe_range in the bag'
    if len(probe.zero_m):
        zero_text = f'{np.median(probe.zero_m):.4f} m'
        if np.ptp(probe.zero_m) > ZERO_SPREAD_M:
            jumps = np.flatnonzero(np.abs(np.diff(probe.zero_m)) > 1e-6)
            changes = ', '.join(
                f'{probe.zero_t_s[jump + 1] - origin_s:.1f} s '
                f'({probe.zero_m[jump]:.4f} -> {probe.zero_m[jump + 1]:.4f} m)'
                for jump in jumps[:5])
            print(f'warning: the zero changed in the bag: {changes}')

    eta_out = resample(eta_grid, PROBE_FREQUENCY_HZ, args.rate_hz)
    t_out = np.arange(len(eta_out)) / args.rate_hz - lead_s
    np.savetxt(args.output, np.column_stack([t_out, eta_out]), delimiter=',',
               header=f'{time_column},eta_m', comments='', fmt='%.4f,%.6f')

    print(f'topic        {probe.topic}: {len(probe.t_s)} messages, '
          f'{probe.duplicates} duplicate stamps dropped')
    print(f'rate         {1 / step_s:.2f} Hz in (median), {args.rate_hz:g} Hz out')
    print(f'gaps         {gap_text}')
    print(f'zero         {zero_text}')
    print(f'first stamp  {wall(first_s)}')
    print(f'time 0       {wall(origin_s)}: {origin}')
    if lead_s:
        print(f'before 0     {lead_s:.0f} s of the bag kept, at negative times')
    print(f'wrote        {args.output}: {len(eta_out)} rows, {t_out[0]:.1f} to {t_out[-1]:.1f} s')
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Export the probe surface elevation from a bag as a CSV for '
                    'transfer_function.')
    parser.add_argument('bag', help='the bag folder, or one .mcap file in it')
    parser.add_argument('-o', '--output', required=True, help='the CSV to write')
    parser.add_argument('--played', help="play_dat's record: its file t0 becomes time 0 "
                                         '(file_time_s); the bag before it is kept')
    parser.add_argument('--topic', help='default: the only SurfaceElevation topic')
    parser.add_argument('--rate-hz', type=float, default=50.0,
                        help="the motion file's rate; default 50, as generate_waves writes")
    parser.add_argument('--max-gap-share', type=float, default=MAX_GAP_SHARE,
                        help=f'refuse more gaps than this; default {MAX_GAP_SHARE}')
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    try:
        return export(args)
    except Refused as error:
        print(f'refused: {error}', file=sys.stderr)
        return 1
    except (BadInput, OSError) as error:
        print(f'error: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
