# Sketch: the probe CSV on the file's time (TODO 68 and 69)

What to change in `probe_bag_to_csv` and `transfer_function` so the probe passes its end-to-end
check: `transfer_function` finds every run in a `--played` probe CSV with no `--offset-s`, and
keeps the bag before `file t0` for the stillness check.

**Status (2026-12-04):** done in `9d00c15`; the *Check* passed on 2026-12-03's data (TODO 68,
69), with 11 s kept before `file t0`, not 12 (the bag started 11.9 s before it). Checked against `wave-probe` at `e7bd79b` (with `catman_bin`);
line numbers hold for that commit. Each change names the function or block it goes in.

Where the tests and docs differ from the plan below:

- Test 4 shifts the CSV by −1.07 s, not 1 s. Decision 5's error only fires when the shift puts
  run 0's lag between two of its crests (outside ±0.4 T). At +1.0 s the walk locks run 0 a period
  off and run 1 a whole period off, and only the `late` warning shows it (its own test). A
  clock error that is a whole period of every run in the file shows nowhere.
- Test 3: on the synthetic check5 the `time_s` CSV is refused by the walk (as on the rig, though
  not via the anchor), so it checks the error has no `chronyc` instead of `from the envelopes`.
- `test_played_puts_time_0_on_the_file_t0` now has t0 2.5 s into the bag: at 2.0 s the first
  stamp's scatter makes it 1.9995 s, and 1 s is kept, as it should be.
- `test_read_record_takes_a_bin` (`test_catman_bin.py`) takes the third return value.
- Docs: `transfer_function`'s are in `LAB_PERSONNEL.md` (*Transfer gain from a run*), not
  `README.md`.

## Problem

2026-12-03, check5 ([rig_test_2026-12-03.md](rig_test_2026-12-03.md)): `check5.dat` is 0.6 s ×
30, then 1.0 s × 15. `probe_bag_to_csv --played` wrote `probe.csv` with time 0 at `file t0`.

- **68.** With no `--offset-s`, `transfer_function` anchors on run 0 by correlating the
  envelopes (`anchor_from_envelopes()`). The correlation is not normalised, so run 1's waves,
  about 3× larger, won: the anchor landed at 78.56 s, reported as "the only match". `--run 1`
  then failed (`run 1 is not inside the record (it stops at 118.8 s)`). With `--offset-s 0`
  both runs are right (0.904 and 1.144, coherence 1.00).
- **69.** `export()` starts the grid at `file t0` and drops the 12 s of bag before it, so
  `transfer_function` warned `only 2.0 s of record before the run (the stillness check wants
  10 s)`.

The search was never needed: `--played` already puts the record on the file's time. Both Pis'
clocks are within a few ms (2026-12-01: +8 ppm, offset 0 right on 2026-12-03), and `play_dat`'s
goals start 0–50 ms late, well inside the walk's ±0.4 T window (±240 ms at 0.6 s).

## Decisions

1. **The CSV says when its time is the file's.** With `--played`, the time column is named
   `file_time_s`; without it, `time_s` as today. A column name, not a comment line: `read_csv()`
   parses every row after the header as numbers, and catman exports and old CSVs keep working.
2. **The bag before `file t0` is kept at negative times**, from a whole number of seconds
   before `file t0`. A whole second is a whole number of samples at 20 Hz in and at 50 Hz (or
   any whole-Hz rate) out, so file time 0 is a row.
3. **`transfer_function` skips the anchor search on a `file_time_s` record** and starts the walk
   at the file time: the record's first row is at `t[0]` on the file, so the offset is
   `-t[0]` in the record's own seconds. The walk's ±0.4 T then finds the goal lateness and the
   drive's lag, as it does after an anchor today. No match quality: nothing was searched.
4. **Offsets on a `file_time_s` record are printed, and given with `--offset-s`, in file time**,
   so on time is about 0 whatever the lead. Internally `a_k` stays in the record's own seconds,
   as `on_file_time()` and `walk()` expect: shift by `t[0]` on the way in and out.
5. **If the walk leaves its window on a file-time record**, the Pis' clocks differ: say so in
   the error (`chronyc tracking` on both), instead of only "give --offset-s".

Not in this sketch: normalising the envelope correlation (TODO 68's option 2). Only a catman
record without a stroke channel uses the envelopes after this, and ladertanken's records have
the draw wire. Do it if one ever fails the same way.

## Changes

How to read the code blocks: each shows the code as it is now, with a few unchanged lines on
each side for context.

- `# new`: add this line.
- `# removed`: delete this line.
- `# indented`: the same line, moved one level in.
- Unmarked: unchanged.
- `...`: unchanged lines left out.

A changed line appears twice: the old one marked `# removed`, followed by the new one marked
`# new`.

### 1. `probe_bag_to_csv.py` (69)

Constants ([line 31](wave_probe/src/probe_bag_to_csv.py#L31)):

```python
ELEVATION_TYPE = 'wave_probe_interfaces/msg/SurfaceElevation'
RANGE_TYPE = 'sensor_msgs/msg/Range'
LEAD_STEP_S = 1.0             # the bag before file t0 is kept in whole seconds (TODO 69)    # new
FILE_TIME_COLUMN = 'file_time_s'   # the time column with --played; transfer_function reads it  # new
```

`export()`, the `--played` block ([lines 237–246](wave_probe/src/probe_bag_to_csv.py#L237-L246)).
Today `start_s` is both time 0 and the grid's first point. These become two names: `origin_s`
is time 0 and `start_s` is the grid's first point. `lead_s` is how far apart they are:

```python
    if args.played:
        t0_s, last_end_s = read_played(args.played)
        if first_s > t0_s + 0.5 / PROBE_FREQUENCY_HZ:
            raise Refused(f'the bag starts {first_s - t0_s:.1f} s after the file; start '
                          'ros2 bag record before play_dat')
        start_s, origin = t0_s, f'file t0 of {pathlib.Path(args.played).name}'           # removed
        lead_s = max(0.0, np.floor((t0_s - first_s) / LEAD_STEP_S) * LEAD_STEP_S)         # new
        origin_s, start_s = t0_s, t0_s - lead_s                                            # new
        time_column, origin = FILE_TIME_COLUMN, f'file t0 of {pathlib.Path(args.played).name}'  # new
        if last_end_s is not None and probe.t_s[-1] < last_end_s:
            print(f'warning: the bag ends {last_end_s - probe.t_s[-1]:.1f} s before the last '
                  f'goal ended (at {probe.t_s[-1] - t0_s:.1f} s on the file)')
    else:
        start_s, origin = first_s, 'the first sample (no --played; find --offset-s by hand)'  # removed
        origin_s = start_s = first_s                                                   # new
        lead_s, time_column = 0.0, 'time_s'                                            # new
        origin = 'the first sample (no --played; find --offset-s by hand)'             # new

    eta_grid, gap = to_grid(probe.t_s, probe.eta_m, start_s)
```

The `to_grid()` call stays as it is, because the grid still starts at `start_s`, which is now
earlier.

The gap report ([line 251](wave_probe/src/probe_bag_to_csv.py#L251)) and the zero report
([line 266](wave_probe/src/probe_bag_to_csv.py#L266)) give times after time 0, not after the
grid's start:

```python
    long_s, long_at_s = longest_gap(gap, PROBE_FREQUENCY_HZ)
    long_at_s -= lead_s                                                                # new
```

```python
            changes = ', '.join(
                f'{probe.zero_t_s[jump + 1] - start_s:.1f} s '                         # removed
                f'{probe.zero_t_s[jump + 1] - origin_s:.1f} s '                        # new
```

The output ([lines 271–274](wave_probe/src/probe_bag_to_csv.py#L271-L274)):

```python
    eta_out = resample(eta_grid, PROBE_FREQUENCY_HZ, args.rate_hz)
    t_out = np.arange(len(eta_out)) / args.rate_hz                                     # removed
    t_out = np.arange(len(eta_out)) / args.rate_hz - lead_s                            # new
    np.savetxt(args.output, np.column_stack([t_out, eta_out]), delimiter=',',
               header='time_s,eta_m', comments='', fmt='%.4f,%.6f')                    # removed
               header=f'{time_column},eta_m', comments='', fmt='%.4f,%.6f')            # new
```

The summary ([lines 282–283](wave_probe/src/probe_bag_to_csv.py#L282-L283)):

```python
    print(f'first stamp  {wall(first_s)}')
    print(f'time 0       {wall(start_s)}: {origin}')                                   # removed
    print(f'time 0       {wall(origin_s)}: {origin}')                                  # new
    if lead_s:                                                                         # new
        print(f'before 0     {lead_s:.0f} s of the bag kept, at negative times')       # new
    print(f'wrote        {args.output}: {len(eta_out)} rows, {t_out[-1]:.1f} s')       # removed
    print(f'wrote        {args.output}: {len(eta_out)} rows, {t_out[0]:.1f} to {t_out[-1]:.1f} s')  # new
    return 0
```

The module docstring ([line 7](wave_probe/src/probe_bag_to_csv.py#L7)) and the help text for
`--played` ([line 293](wave_probe/src/probe_bag_to_csv.py#L293)):

```python
motion file's rate. With --played (play_dat's record), time 0 is the file's time 0.             # removed
motion file's rate. With --played (play_dat's record), time 0 is the file's time 0, in a        # new
file_time_s column; the bag before it is kept at negative times.                                # new
```

```python
    parser.add_argument('--played', help="play_dat's record: its file t0 becomes time 0")      # removed
    parser.add_argument('--played', help="play_dat's record: its file t0 becomes time 0 "      # new
                                         '(file_time_s); the bag before it is kept')           # new
```

### 2. `transfer_function.py`: reading the record (68)

Constants ([line 42](rig_controller/src/transfer_function.py#L42)):

```python
ENVELOPE_SMOOTH_TP = 3   # smooth the envelope over this many wave periods
FILE_TIME_COLUMN = 'file_time_s'   # probe_bag_to_csv --played: the record's time is the file's  # new
```

`read_record()` ([lines 65–78](rig_controller/src/transfer_function.py#L65-L78)) gains a third
return value: the time on the file of the record's first row, or `None` when the record keeps
its own time. `read_catman_bin()` lives in `catman_bin.py` and is not changed. Only the call
here adds the `None`:

```python
def read_record(path: str) -> tuple[float, dict[str, np.ndarray]]:                               # removed
def read_record(path: str) -> tuple[float, dict[str, np.ndarray], float | None]:                 # new
    """
    Return the sample interval [s] and {channel name: values} of a record.                       # removed
    Return the sample interval [s], {channel name: values} and the first row's file time.        # new

    catman's binary file (.BIN), its ASCII export (first line HBM_CATMAN_DATAFILE...) or a CSV
    with time [s] first.
    The file time is the CSV's first time when its time column is FILE_TIME_COLUMN               # new
    (probe_bag_to_csv --played), else None: the record keeps its own time.                       # new
    """
    if path.lower().endswith('.bin'):
        return read_catman_bin(path)                                                             # removed
        return (*read_catman_bin(path), None)                                                    # new
    with open(path, newline='', encoding='cp1252') as f:
        lines = f.read().splitlines()
    if lines and lines[0].startswith('HBM_CATMAN_DATAFILE'):
        return read_catman_ascii(path, lines)
    return read_csv(path, lines)
```

`read_catman_ascii()`: the signature ([line 81](rig_controller/src/transfer_function.py#L81))
and the last line ([line 106](rig_controller/src/transfer_function.py#L106)):

```python
def read_catman_ascii(path: str, lines: list[str]) -> tuple[float, dict[str, np.ndarray]]:      # removed
def read_catman_ascii(path: str, lines: list[str]                                               # new
                      ) -> tuple[float, dict[str, np.ndarray], None]:                           # new
    ...
    return dt, {n: values[:, i] for i, n in enumerate(names) if not n.lower().startswith('time')}  # removed
    return (dt, {n: values[:, i] for i, n in enumerate(names) if not n.lower().startswith('time')},  # new
            None)                                                                                  # new
```

`read_csv()` ([lines 109–118](rig_controller/src/transfer_function.py#L109-L118)):

```python
def read_csv(path: str, lines: list[str]) -> tuple[float, dict[str, np.ndarray]]:                 # removed
    """Return dt [s] and {name: values} from a CSV, time [s] first. Refuse a non-uniform time."""  # removed
def read_csv(path: str, lines: list[str]) -> tuple[float, dict[str, np.ndarray], float | None]:   # new
    """                                                                                            # new
    Return dt [s], {name: values} and the first time if it is the file's, from a CSV.              # new
                                                                                                   # new
    Time [s] first. Refuse a non-uniform time.                                                     # new
    """                                                                                            # new
    rows = list(csv.reader(lines))
    names = rows[0]
    values = np.array([[float(v) for v in r] for r in rows[1:] if r])
    t = values[:, 0]
    step = np.diff(t)
    if len(t) < 2 or step.min() <= 0 or np.abs(step - step.mean()).max() > 1e-3 * step.mean():
        raise ValueError(f'{path}: the time column ({names[0]}) is not uniform')
    return float(step.mean()), {name: values[:, i] for i, name in enumerate(names) if i > 0}       # removed
    first_file_time_s = float(t[0]) if names[0] == FILE_TIME_COLUMN else None                     # new
    return (float(step.mean()), {name: values[:, i] for i, name in enumerate(names) if i > 0},     # new
            first_file_time_s)                                                                     # new
```

### 3. `transfer_function.py`: `analyse()`, the timeline (68)

Step 3 ([line 607](rig_controller/src/transfer_function.py#L607)):

```python
    # 3. record
    record_dt, channels = read_record(args.record)                                     # removed
    record_dt, channels, record_file_time_s = read_record(args.record)                 # new
```

Step 4 ([lines 617–658](rig_controller/src/transfer_function.py#L617-L658)) does three new
things:

- `shift_s` converts the record's own seconds to file time, for the values given and printed
  (decision 4). It is 0 for every other record, so they behave as before.
- A record on the file's time skips the anchor search. The `if s_all` becomes an `elif`, so the
  stroke and envelope branches keep their indentation. Only the match-quality lines move in.
- If the walk fails on a record on the file's time, the error names the clocks.

```python
    # 4. timeline: anchor on the first run, walk the runs, fit the drift; or --offset-s
    played = [r for r in table if r['end_s']]
    first = played[0]
    y_walk = s_all if s_all is not None else lag_90(eta_travel)    # the probe: decision 6
    rests = [float(b['start_s']) - float(a['end_s']) for a, b in zip(table, table[1:])]
    min_sep = round(min(rests, default=10 * run_period(first)) / dt)
    shift_s = record_file_time_s or 0.0     # record seconds + shift_s = file time (TODO 68)   # new
    walked: Timeline | None = None
    if args.offset_s is not None:
        a_k, how = args.offset_s, '--offset-s'                                                  # removed
        a_k, how = args.offset_s - shift_s, '--offset-s'                                        # new
        own = None
        ...
        eps_fit = own
    else:
        if s_all is not None:                                                                   # removed
        if record_file_time_s is not None:  # the record is on the file's time: no search       # new
            anchor_s = -record_file_time_s                                                      # new
            how = f"from the record's {FILE_TIME_COLUMN} (play_dat's file t0)"                  # new
        elif s_all is not None:                                                                 # new
            anchor_s, quality = anchor_from_stroke(x_file, s_all, dt, first, min_sep)
            how = 'from the stroke'
        else:
            anchor_s, quality = anchor_from_envelopes(x_file, eta_travel, dt, first,
                                                      run_period(first), min_sep)
            how = 'from the envelopes'
        if record_file_time_s is None:                                                          # new
            how += (f"; anchor the only match, run {first['run']}" if np.isinf(quality)         # indented
                    else f"; anchor {quality:.1f}x the next, run {first['run']}")               # indented
            if quality < MATCH_MIN:                                                             # indented
                raise ValueError(f'anchor {anchor_s:.1f} s ({how}): an unclear match, below '   # indented
                                 f'{MATCH_MIN}x; give --offset-s')                              # indented
        pieces_walked = walk(x_file, y_walk, dt, played, anchor_s)                              # removed
        try:                                                                                    # new
            pieces_walked = walk(x_file, y_walk, dt, played, anchor_s)                          # new
        except ValueError as error:                                                             # new
            if record_file_time_s is None:                                                      # new
                raise                                                                           # new
            raise ValueError(f"{error}. The record is on the file's time, so the RPi4's clock "  # new
                             "is probably off the RPi5's: compare `chronyc tracking` on both"   # new
                             ) from error                                                       # new
        if not any(k == args.run for k, _, _, _ in pieces_walked):
            raise ValueError(f'run {args.run} is not inside the record (it stops at '
                             f'{len(eta_all) * dt:.1f} s)')                                     # removed
                             f'{len(eta_all) * dt + shift_s:.1f} s)')                           # new
        walked = fit_timeline(pieces_walked)
        a_k = walked.a[args.run]
        eps_fit = walked
```

Step 9, the printed offsets ([line 743](rig_controller/src/transfer_function.py#L743) and
[line 748](rig_controller/src/transfer_function.py#L748)):

```python
        f"offset       {a_k:.3f} s at the run's start ({how})",                                 # removed
        f"offset       {a_k + shift_s:.3f} s at the run's start ({how})",                       # new
```

```python
            'runs         at each start [s]: ' + ' '.join(f'{walked.a[k]:.3f}' for k in runs),  # removed
            'runs         at each start [s]: ' + ' '.join(f'{walked.a[k] + shift_s:.3f}'        # new
                                                      for k in runs),                           # new
```

The help text for `--offset-s` ([line 785](rig_controller/src/transfer_function.py#L785)):

```python
                        help="this run's start in the record less its file time; skips the walk")  # removed
                        help="this run's start in the record less its file time (on a "           # new
                             'file_time_s record: how late it started on the file); '              # new
                             'skips the walk')                                                     # new
```

These need no change:

- `late_by_run()`: it takes differences of `walked.a`, so `shift_s` cancels.
- `on_file_time()`, `check_still()` and step 5: they keep `a_k` in the record's own seconds.

With the lead kept (69), step 5's `n_before` reaches the full 10 s.

## Tests (Claude's)

`rig_controller/test/test_transfer_function.py`:

1. **The 2026-12-03 case.** `make_session()` with 0.6 s × 30 and 1.0 s × 15 at 1/60 (the 1.0 s
   waves come out about 3× higher, as on the rig); a probe-only CSV, `file_time_s,eta_m`, from
   −12 s. `--run 1` and `--run 0` with no `--offset-s`: the offset is the drive's and water's lag
   (±20 ms) and `how` names `file_time_s`. Written first, it fails on today's code as on the rig.
2. **`--offset-s 0` on that CSV** gives the same windows as the walk, within a sample (file time).
3. **The same CSV with `time_s`** still goes through the envelopes (`from the envelopes`), so the
   old path is unchanged.
4. **Clocks apart.** The CSV's times shifted by 1 s: refused, and the error names `chronyc`.
5. `read_csv()` returns the first time for `file_time_s` and `None` for `time_s` and `Time`;
   `read_catman_ascii()` and `read_record()` on a `.bin` return `None`.

`wave_probe/test/test_probe_bag_to_csv.py`:

6. **A bag 12.3 s before `file t0`** gives `file_time_s,eta_m`, a first row at −12.0 s, a row at
   0.000 s, and the sine's phase at file time unchanged.
7. **A bag that starts at `file t0`** (within half a sample) gives a first row at 0.
8. **Without `--played`**: `time_s` from 0, as today (the existing tests).
9. The longest gap and a zero change are reported at their time after `file t0`, not after the
   grid's start.
10. `test_csv_is_what_transfer_function_reads` takes the three return values, and checks the
    first time is `None` without `--played` and −12.0 with it.

## Docs (Claude's)

- `wave_probe/README.md`, *Bag to CSV*: the column is `file_time_s` with `--played`, the bag
  before `file t0` is kept at negative times, and `transfer_function` then needs no
  `--offset-s`; given anyway, it is in file time.
- `README.md`, *transfer_function*: the same one line on `file_time_s` records.

## Check (laptop, on 2026-12-03's data)

```bash
cd ~/ros_ws && colcon build --packages-select rig_controller wave_probe
cd ~/wave_sessions/2026-12-03_check5
ros2 run wave_probe probe_bag_to_csv check5_probe -o probe.csv \
  --played check5_played_20261203-130908.txt
for run in 0 1; do
  ros2 run rig_controller transfer_function check5.dat ladertanken --run $run --record probe.csv \
    --probe eta_m --probe-distance-m 3.0 --depth-m 1.0 -o hc_run$run --plot
done
```

Pass:
- `probe_bag_to_csv`: `before 0     12 s of the bag kept`, rows from −12.0 s.
- Both runs found with no `--offset-s`, `how` names `file_time_s`, offsets near 0 (within
  ~50 ms of each other, as WP1's 0 / 19 ms), no `late` warning.
- Gains as with `--offset-s 0`: run 0 0.904, run 1 1.144.
- No `only 2.0 s of record before the run` warning.
- WP1 unchanged: the two catman commands of the plan's step 7 still give 0.895 and 1.130.
