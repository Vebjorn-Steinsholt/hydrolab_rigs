"""
Tests for src/catman_bin.py, on .BIN files written here field by field.

write_catman_bin() lays the header out as read_catman_bin() expects it (file version 5012,
after catmanreader.py). So these tests check the reader against its own idea of the format:
the fields in order, the offsets, the refusals. Whether that idea matches the files
ladertanken's catman writes, only a real record can show: the check5 diff of the .BIN against
its ASCII export (TODO).

The last test writes the transfer_function session's record as a .BIN and requires the same
output as from the CSV: the check5 diff, on a synthetic record.

    cd ~/ros_ws/src/hydrolab_rigs
    python3 -m pytest rig_controller/test/test_catman_bin.py -v
"""

import csv
import pathlib
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import test_transfer_function as ttf  # noqa: E402  (its session fixture and tool runner)
from test_transfer_function import session  # noqa: E402,F401  (the fixture, by name)

sys.path.insert(0, str(ttf.SRC))
from catman_bin import read_catman_bin, SUPPORTED_VERSION  # noqa: E402,I100,I101

DT_S = 0.005  # 200 Hz, as ladertanken records


def text(s):
    """Return a string with its 2-byte length in front, in cp1252."""
    raw = s.encode('cp1252')
    return struct.pack('<h', len(raw)) + raw


def channel_header(name, sample_count, value_bytes, dt_ms, extended_pad=0):
    """Return one channel's header, laid out as in TestOscillator.bin."""
    extended = struct.pack('<dd', 0.0, dt_ms) + b'\x00' * extended_pad
    sensor_info = b'\x00\x00\x01\x00' + name.encode('cp1252').ljust(64)
    return (struct.pack('<h', 1)                    # location
            + struct.pack('<i', sample_count)
            + text(name) + text('m/s²') + text('a comment')
            + struct.pack('<h', 0)                  # format
            + struct.pack('<h', value_bytes)
            + struct.pack('<d', 45000.0)            # date
            + struct.pack('<i', len(extended)) + extended
            + struct.pack('<BB', 1, 0)              # linearisation mode, user scale type
            + struct.pack('<B', 2) + struct.pack('<2d', 1.0, 0.0)  # its points
            + struct.pack('<h', 3)                  # thermocouple type
            + text('a formula')
            + struct.pack('<i', len(sensor_info)) + sensor_info)


def write_catman_bin(path, channels, *, dt_ms=DT_S * 1000, version=SUPPORTED_VERSION,
                     value_bytes=8, dt_ms_by_name=None, extended_pad=0, gap=16, cut=0):
    """
    Write {name: values} as catman's .BIN and return the path.

    value_bytes: 8 (float64), 4 (float32) or anything else (int16, which the reader refuses).
    dt_ms_by_name: a channel's own interval. extended_pad: bytes the extended header holds past
    the fields the reader takes (it must jump to its end). gap: bytes between the header and
    the data (the reader must start at the header's data offset). cut: bytes left off the end.
    """
    dtype = {8: '<f8', 4: '<f4'}.get(value_bytes, '<i2')
    dt_ms_by_name = dt_ms_by_name or {}
    names = list(channels)
    head = (text('file comment') + b''.join(text(f'reserved {i}') for i in range(32))
            + struct.pack('<h', len(names))
            + struct.pack('<i', max(len(v) for v in channels.values()))
            + struct.pack(f'<{len(names)}i', *range(len(names)))
            + struct.pack('<i', 1)
            + b''.join(channel_header(n, len(channels[n]), value_bytes,
                                      dt_ms_by_name.get(n, dt_ms), extended_pad)
                       for n in names))
    data_offset = 2 + 4 + len(head) + gap
    content = (struct.pack('<hi', version, data_offset) + head + b'\xff' * gap
               + b''.join(np.asarray(channels[n], dtype).tobytes() for n in names))
    pathlib.Path(path).write_bytes(content[:len(content) - cut])
    return str(path)


def three_channels(n=1000):
    rng = np.random.default_rng(1)
    return {'Time  1 - default sample rate': np.arange(n) * DT_S,
            'WP1': rng.normal(0, 20, n),
            'WM_Position': 250 + rng.normal(0, 50, n)}


# ---------------------------------------------------------------- a real file

REAL_FILE = pathlib.Path(__file__).resolve().parent / 'data' / 'TestOscillator.bin'


def test_real_file():
    """
    TestOscillator.bin: the oscillator's first move (2026-11-09), from catman.

    The values at fixed indices were read on 2026-12-03, once the walk stepped over each
    channel's sensor info. That walk is backed by what doesn't depend on it: the time channel
    counts 0, 0.005, ... 22.115 s, and the four channels end at byte 145 664, the number in
    the header's first reserved string.
    """
    dt, values = read_catman_bin(str(REAL_FILE))
    assert dt == 0.005
    assert list(values) == ['6047 Position', 'WM_Position', 'WP1']
    assert all(len(v) == 4424 for v in values.values())
    content = REAL_FILE.read_bytes()
    time = np.frombuffer(content, '<f8', 4424, 4096)
    np.testing.assert_allclose(time, np.arange(4424) * 0.005, atol=1e-5)
    assert b'145664' in content[:200] and 4096 + 4 * 4424 * 8 == 145664
    assert values['6047 Position'][2500] == pytest.approx(-0.034940627011224024, abs=1e-15)
    assert values['WM_Position'][0] == pytest.approx(-0.03958145072559205, abs=1e-15)
    assert values['WP1'][4423] == pytest.approx(-0.00646394263376493, abs=1e-15)


# ---------------------------------------------------------------- written and read back

def test_values_and_dt_come_back_exactly(tmp_path):
    channels = three_channels()
    dt, values = read_catman_bin(write_catman_bin(tmp_path / 'r.BIN', channels))
    assert dt == pytest.approx(DT_S, rel=1e-12)
    assert list(values) == ['WP1', 'WM_Position']  # time left out, the rest in order
    for name in values:
        assert values[name].dtype == np.float64
        np.testing.assert_array_equal(values[name], channels[name])


def test_four_byte_floats(tmp_path):
    channels = three_channels()
    _, values = read_catman_bin(write_catman_bin(tmp_path / 'r.BIN', channels, value_bytes=4))
    assert values['WP1'].dtype == np.float64
    np.testing.assert_array_equal(values['WP1'], channels['WP1'].astype(np.float32))


def test_names_in_the_windows_code_page(tmp_path):
    channels = {'Bølgehøyde µm°': np.ones(10)}
    _, values = read_catman_bin(write_catman_bin(tmp_path / 'r.BIN', channels))
    assert list(values) == ['Bølgehøyde µm°']


def test_extended_header_and_gap_are_stepped_over(tmp_path):
    channels = three_channels(200)
    path = write_catman_bin(tmp_path / 'r.BIN', channels, extended_pad=137, gap=1024)
    dt, values = read_catman_bin(path)
    assert dt == pytest.approx(DT_S, rel=1e-12)
    np.testing.assert_array_equal(values['WM_Position'], channels['WM_Position'])


# ---------------------------------------------------------------- refusals

def test_other_version_is_refused(tmp_path):
    path = write_catman_bin(tmp_path / 'r.BIN', three_channels(), version=5011)
    with pytest.raises(ValueError, match='version 5011.*ASCII'):
        read_catman_bin(path)


def test_integer_values_are_refused(tmp_path):
    path = write_catman_bin(tmp_path / 'r.BIN', three_channels(), value_bytes=2)
    with pytest.raises(ValueError, match='2-byte integers'):
        read_catman_bin(path)


def test_channels_of_different_length_are_refused(tmp_path):
    channels = three_channels()
    channels['WP1'] = channels['WP1'][:-1]
    with pytest.raises(ValueError, match='differ in length or sample rate'):
        read_catman_bin(write_catman_bin(tmp_path / 'r.BIN', channels))


def test_channels_of_different_rate_are_refused(tmp_path):
    path = write_catman_bin(tmp_path / 'r.BIN', three_channels(),
                            dt_ms_by_name={'WP1': 10.0})
    with pytest.raises(ValueError, match='differ in length or sample rate'):
        read_catman_bin(path)


def test_cut_short_file_is_refused(tmp_path):
    path = write_catman_bin(tmp_path / 'r.BIN', three_channels(), cut=1)
    with pytest.raises(ValueError, match='cut short'):
        read_catman_bin(path)


# ---------------------------------------------------------------- through transfer_function

@pytest.mark.parametrize('suffix', ['.BIN', '.bin'])
def test_read_record_takes_a_bin(tmp_path, suffix):
    channels = three_channels()
    dt, values, file_time_s = ttf.tf.read_record(write_catman_bin(tmp_path / f'r{suffix}',
                                                                  channels))
    assert dt == pytest.approx(DT_S, rel=1e-12)
    assert file_time_s is None                  # catman keeps its own time
    np.testing.assert_array_equal(values['WP1'], channels['WP1'])


def test_bin_gives_the_same_output_as_the_csv(capsys, session):  # noqa: F811
    """The check5 diff: one record as CSV and as .BIN, the same transfer function."""
    with open(session['record'], newline='') as f:
        rows = list(csv.reader(f))
    channels = {name: np.array([float(r[i]) for r in rows[1:]])
                for i, name in enumerate(rows[0])}
    bin_record = write_catman_bin(session['dir'] / 'record.BIN', channels,
                                  dt_ms=1000 / ttf.RATE_HZ)
    outputs = {}
    for record, name in ((session['record'], 'from_csv'), (bin_record, 'from_bin')):
        code, out, err, cols = ttf.call(capsys, session, record=record, name=name)
        assert code == 0, err
        outputs[name] = (out.replace(record, '<record>'), cols)
    assert outputs['from_bin'][0] == outputs['from_csv'][0]
    assert outputs['from_bin'][1].keys() == outputs['from_csv'][1].keys()
    for column in outputs['from_csv'][1]:
        np.testing.assert_array_equal(outputs['from_bin'][1][column],
                                      outputs['from_csv'][1][column], err_msg=column)
