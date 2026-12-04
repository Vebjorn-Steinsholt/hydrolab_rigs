# Sketch: `transfer_function` reads catman's `.BIN` (TODO 70)

What to add so `transfer_function --record` takes catman's binary file as it comes off the stick,
without the ASCII export after each run.

**Status (2026-12-04):** done in `e7bd79b`; the *Check* passed on 2026-12-03's data (TODO 70).
Written against `wave-probe` at `30e5d70`; line numbers hold for that commit. The reader below was run on `check5.BIN`, `Calib20oct.BIN`, `item38.bin`
and `TestOscillator.bin` from the stick: see *What the files showed*.

## Starting point

`catmanreader.py` by David Kristiansen (NTNU, 2019), a reader of catman's binary format. Its
header walk is the map for this one: the fields, their order and the version switches. It isn't
copied in, because:

- `struct.unpack("l", ...)` reads a 4-byte field with the platform's `long`, which is 8 bytes on
  64-bit Linux: the first header read fails on the laptop (`unpack requires a buffer of 8
  bytes`). It was written on Windows.
- It imports `h5py` and `scipy` for its exports; `h5py` isn't on the laptop.
- It decodes text as UTF-8; catman writes cp1252, so `ACC_16447_X`'s unit `m/s²` breaks.
- It has no licence, and the repository is Apache-2.0. A rewrite with credit avoids the question.

The credit goes in the new module's docstring.

## What the files showed

| File | Version | Channels | dt | Values |
|---|---|---|---|---|
| `check5.BIN` (2026-12-03) | 5012 | 7, incl. `Time  1 - default sample rate`, `WM_Position`, `WP1`, 3 accelerometer axes | 5.0 (ms) | 8-byte floats |
| `Calib20oct.BIN` (2026-10-20) | 5012 | 10 | 5.0 | 8-byte floats |
| `item38.bin` | 5012 | 3 | 5.0 | 8-byte floats |
| `TestOscillator.bin` | 5012 | 4 | 5.0 | 8-byte floats |

- **Values are in engineering units**, as in the export: `check5.BIN`'s `WM_Position` and
  `WP1` equal `check5.ASC`'s within 5 µm, the ASC's rounding, with the same 29 077 samples. WP1's
  0.0237 m/V is already applied: no scaling from the header.
- **dt is in ms** (5.0; the ASC: `dt =5 ms`).
- **The time channel is stored** like any other; left out, as `read_catman_ascii()` does.
- **The channels lie one after another from the data offset** (4096 in `check5.BIN`), each
  `samples × 8` bytes. The file is padded after the last one.
- **`transfer_function` on `check5.BIN`** (WP1, runs 0 and 1, the commands of
  [rig_test_2026-12-03.md](rig_test_2026-12-03.md)) gives result files identical to the ASC's
  but for the `commit`, `wavemaker` and `record` lines: offsets 23.811 / 23.831 s, the same gains.

## Decisions

1. **Its own module, `rig_controller/src/catman_bin.py`**, not inside `transfer_function.py`:
   the credit stays with the code it belongs to, and a later tool (the oscillator's
   accelerometer channels, say) can import it without `transfer_function`.
2. **Version 5012 only.** Every file on the stick is 5012, and the older switches in
   `catmanreader.py` can't be checked here. Another version is refused by name, with "export
   the record to ASCII".
3. **Floats only.** 8-byte (all our files) and 4-byte floats; 2-byte integers are raw counts
   that need the header's scaling, so they are refused the same way.
4. **Refused, not guessed:** channels of different length or rate (`transfer_function` takes
   one dt), and a file shorter than its header says, e.g. catman stopped mid-write, as in
   check5's first attempt.
5. **Chosen by extension** (`.bin`, any case) in `read_record()`, before the file is opened as
   text.

## Changes

### 1. `rig_controller/src/catman_bin.py`, new

```python
"""
Read catman's binary record (.BIN): the sample interval and {channel name: values}.

Based on catmanreader.py by David Kristiansen (NTNU, 2019), a reader of catman's binary
format: the header's layout and field order come from it. This is a smaller rewrite for the
files ladertanken's catman writes (file version 5012, values as 8-byte floats in engineering
units), with little-endian fields that read the same on Linux as on Windows.
"""

import struct

import numpy as np


SUPPORTED_VERSION = 5012              # every BIN on the lab stick, 2026-10-20 to 2026-12-03
VALUE_TYPES = {8: '<f8', 4: '<f4'}    # bytes per value -> numpy type; 2-byte ints are raw counts


class HeaderReader:
    """Read the header's fields in the order catman wrote them."""

    def __init__(self, content: bytes):
        """Start at the file's first byte."""
        self.content = content
        self.position = 0

    def number(self, code: str) -> float:
        """Read one field: 'B' 1-byte, 'h' 2-byte or 'i' 4-byte integer, 'd' 8-byte float."""
        (value,) = struct.unpack_from('<' + code, self.content, self.position)
        self.position += struct.calcsize('<' + code)
        return value

    def text(self) -> str:
        """Read a string with its 2-byte length in front, in catman's Windows code page."""
        length = self.number('h')
        raw = self.content[self.position:self.position + length]
        self.position += length
        return raw.decode('cp1252')

    def skip(self, byte_count: int) -> None:
        """Step over fields this reader doesn't keep."""
        self.position += byte_count


def read_catman_bin(path: str) -> tuple[float, dict[str, np.ndarray]]:
    """
    Return dt [s] and {name: values} from catman's binary record.

    The values are in engineering units, as in catman's ASCII export. The time channel is left
    out, as in read_catman_ascii(). Refuse another file version, values that aren't floats,
    channels of different length or rate, and a file shorter than its header says.
    """
    with open(path, 'rb') as file:
        content = file.read()
    header = HeaderReader(content)
    version = header.number('h')
    if version != SUPPORTED_VERSION:
        raise ValueError(f'{path}: catman file version {version}; this reader knows '
                         f'{SUPPORTED_VERSION} only: export the record to ASCII (.ASC)')
    data_offset = header.number('i')
    header.text()                              # the file's comment
    for _ in range(32):                        # reserved strings
        header.text()
    channel_count = header.number('h')
    header.skip(4 + 4 * channel_count + 4)     # longest channel, header offsets, reduction factor

    channels = []                              # (name, samples, bytes per value, dt [ms])
    for _ in range(channel_count):
        header.skip(2)                         # place in catman's database
        sample_count = header.number('i')
        name = header.text()
        header.text()                          # unit
        header.text()                          # comment
        header.skip(2)                         # format
        value_bytes = header.number('h')
        header.skip(8)                         # time of the measurement
        extended_size = header.number('i')
        extended_start = header.position
        header.skip(8)                         # T0
        dt_ms = header.number('d')
        header.position = extended_start + extended_size
        header.skip(2)                         # linearisation mode, user scale type
        header.skip(8 * header.number('B'))    # user scale points
        header.skip(2)                         # thermocouple type
        header.text()                          # formula
        header.skip(header.number('i'))        # sensor database entry
        channels.append((name, sample_count, value_bytes, dt_ms))

    if len({(samples, dt_ms) for _, samples, _, dt_ms in channels}) != 1:
        raise ValueError(f'{path}: the channels differ in length or sample rate: '
                         + ', '.join(f'{name} {samples} at {dt_ms} ms'
                                     for name, samples, _, dt_ms in channels))
    data_end = data_offset + sum(samples * width for _, samples, width, _ in channels)
    if data_end > len(content):
        raise ValueError(f'{path}: {len(content)} bytes, the header says {data_end}: '
                         'the file is cut short (did catman stop while writing?)')
    values_by_name = {}
    position = data_offset
    for name, sample_count, value_bytes, _ in channels:
        if value_bytes not in VALUE_TYPES:
            raise ValueError(f'{path}: {name} is stored as {value_bytes}-byte integers; export '
                             'the record to ASCII (.ASC)')
        values = np.frombuffer(content, VALUE_TYPES[value_bytes], sample_count, position)
        position += sample_count * value_bytes
        if not name.lower().startswith('time'):
            values_by_name[name] = values.astype(float)
    return channels[0][3] / 1000.0, values_by_name
```

`values.astype(float)` copies: `np.frombuffer` gives a read-only view of `content`.

### 2. `transfer_function.py`

The import, in the one alphabetical group (lines 19–24):

```python
# One group, alphabetical (ament_flake8's import order treats the local modules as third party).
from catman_bin import read_catman_bin
import generate_waves as gw
import numpy as np
```

`read_record()` (lines 64–74), before the file is opened as text:

```python
def read_record(path: str) -> tuple[float, dict[str, np.ndarray]]:
    """
    Return the sample interval [s] and {channel name: values} of a record.

    catman's binary file (.BIN), its ASCII export (first line HBM_CATMAN_DATAFILE...) or a CSV
    with time [s] first.
    """
    if path.lower().endswith('.bin'):
        return read_catman_bin(path)
    with open(path, newline='', encoding='cp1252') as f:
```

**If TODO 68 and 69 are in first** ([probe_file_time_sketch.md](probe_file_time_sketch.md)), `read_record()` returns three values; the BIN line is then
`return (*read_catman_bin(path), None)`: catman's time is its own, as for the ASC.

`--record`'s help (line 771): `'catman binary (.BIN), its ASCII export (.ASC) or CSV'`.

### 3. `rig_controller/CMakeLists.txt`

The module is installed next to the others `transfer_function` imports (line 89):

```cmake
# Imported by play_dat and the generators; the programs are installed without .py.
install(FILES src/play_dat.py src/rig_limits.py src/motion_files.py src/generate_waves.py
  src/catman_bin.py
  DESTINATION lib/${PROJECT_NAME}
)
```

## Tests (Claude's)

`rig_controller/test/test_catman_bin.py`, new. A small writer in the test builds 5012 files
(the layout above) for the refusals; the real layout is checked on a real file:

1. **A real file:** `TestOscillator.bin` (148 KB, 4 channels) copied to
   `rig_controller/test/data/`: the names without the time channel, dt 0.005 s, 4424 samples,
   and three values at fixed indices as read on 2026-12-03 (cross-checked through `check5`'s
   ASC, which is too large to keep in the repository).
2. **Written and read back:** two channels at 200 Hz come back equal, the time channel left out.
3. **4-byte floats** read; **2-byte integers** refused, naming the channel.
4. **Another version** (5011) refused, naming the version and the ASC export.
5. **Cut short:** the file truncated inside the data, refused with `cut short`.
6. **Channels of different length** refused, listing them.
7. **cp1252 text:** a unit `m/s²` doesn't break the walk.

`test_transfer_function.py`:

8. **The same record as `.BIN` and `.ASC`** gives the same result (the existing
   `test_catman_ascii_gives_the_same_as_csv`'s session, also written as BIN by the test's
   writer).

## Docs (Claude's)

- `LAB_PERSONNEL.md`, *Transfer gain from a run* (lines 235, 246, 281): the record is the
  `.BIN` as catman saves it, or the `.ASC` export; the example uses `item38.bin`.
- `README.md`, *transfer_function*: the same in one line.

## Check (laptop, no rig)

```bash
cd ~/ros_ws && colcon build --packages-select rig_controller
cd ~/wave_sessions/2026-12-03_check5     # check5.BIN copied here from the stick, 2026-12-03
for run in 0 1; do
  ros2 run rig_controller transfer_function check5.dat ladertanken --run $run --record check5.BIN \
    --probe WP1 --probe-distance-m 3.0 --depth-m 1.0 --stroke WM_Position \
    --stroke-height-m 1.375 --stroke-scale -1.342 -o wp1_bin_run$run
  diff <(sed 1,5d wp1_run$run.txt) <(sed 1,5d wp1_bin_run$run.txt) && echo "run $run: same as the ASC"
done
```

Pass: both runs `same as the ASC` (the first five lines differ: commit, yaml path, record name).
