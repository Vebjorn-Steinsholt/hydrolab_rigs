# Sketch: the probe CSV on the file's time (TODO 68 and 69)

What to change in `probe_bag_to_csv` and `transfer_function` so the probe passes its end-to-end
check: `transfer_function` finds every run in a `--played` probe CSV with no `--offset-s`, and
keeps the bag before `file t0` for the stillness check.

**Status (2026-12-03):** not started. Checked against `wave-probe` at `4728d8e`; line numbers
hold for that commit. Each change names the function or block it goes in.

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

### 1. `probe_bag_to_csv.py` (69)

A constant next to the others (line 31):

```python
ELEVATION_TYPE = 'wave_probe_interfaces/msg/SurfaceElevation'
RANGE_TYPE = 'sensor_msgs/msg/Range'
LEAD_STEP_S = 1.0             # the bag before file t0 is kept in whole seconds (TODO 69)
FILE_TIME_COLUMN = 'file_time_s'   # the time column with --played; transfer_function reads it
```

`export()`, the `--played` block (lines 236–245). `origin_s` is time 0, `start_s` the grid's
first point, `lead_s` how far before time 0 that is:

```python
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
```

The gap and zero reports, so their times are on time 0, not on the grid's start (lines 249 and
262):

```python
    long_s, long_at_s = longest_gap(gap, PROBE_FREQUENCY_HZ)
    long_at_s -= lead_s
```

```python
            changes = ', '.join(
                f'{probe.zero_t_s[jump + 1] - origin_s:.1f} s '
```

The output (lines 271–273) and the summary (lines 281–282):

```python
    eta_out = resample(eta_grid, PROBE_FREQUENCY_HZ, args.rate_hz)
    t_out = np.arange(len(eta_out)) / args.rate_hz - lead_s
    np.savetxt(args.output, np.column_stack([t_out, eta_out]), delimiter=',',
               header=f'{time_column},eta_m', comments='', fmt='%.4f,%.6f')
```

```python
    print(f'time 0       {wall(origin_s)}: {origin}')
    if lead_s:
        print(f'before 0     {lead_s:.0f} s of the bag kept, at negative times')
    print(f'wrote        {args.output}: {len(eta_out)} rows, {t_out[0]:.1f} to {t_out[-1]:.1f} s')
```

The module docstring (line 7) and `--played`'s help (line 292): "time 0 is the file's time 0,
in a `file_time_s` column; the bag before it is kept at negative times".

### 2. `transfer_function.py`: reading the record (68)

A constant next to the others (line 41):

```python
ENVELOPE_SMOOTH_TP = 3   # smooth the envelope over this many wave periods
FILE_TIME_COLUMN = 'file_time_s'   # probe_bag_to_csv --played: the record's time is the file's
```

`read_record()` and both readers return a third value, the record's first time on the file, or
`None` when the record's time isn't the file's (lines 64–74):

```python
def read_record(path: str) -> tuple[float, dict[str, np.ndarray], float | None]:
    """
    Return the sample interval [s], {channel name: values} and the first row's file time.

    catman's ASCII export (first line HBM_CATMAN_DATAFILE...) or a CSV with time [s] first.
    The file time is the CSV's first time when its time column is FILE_TIME_COLUMN
    (probe_bag_to_csv --played), else None: the record's time is its own.
    """
```

`read_catman_ascii()`, its last line (line 102):

```python
    return (dt, {n: values[:, i] for i, n in enumerate(names) if not n.lower().startswith('time')},
            None)
```

`read_csv()` (lines 105–114):

```python
def read_csv(path: str, lines: list[str]) -> tuple[float, dict[str, np.ndarray], float | None]:
    """
    Return dt [s], {name: values} and the first time if it is the file's, from a CSV.

    Time [s] first. Refuse a non-uniform time.
    """
    rows = list(csv.reader(lines))
    names = rows[0]
    values = np.array([[float(v) for v in r] for r in rows[1:] if r])
    t = values[:, 0]
    step = np.diff(t)
    if len(t) < 2 or step.min() <= 0 or np.abs(step - step.mean()).max() > 1e-3 * step.mean():
        raise ValueError(f'{path}: the time column ({names[0]}) is not uniform')
    first_file_time_s = float(t[0]) if names[0] == FILE_TIME_COLUMN else None
    return (float(step.mean()), {name: values[:, i] for i, name in enumerate(names) if i > 0},
            first_file_time_s)
```

### 3. `transfer_function.py`: `analyse()`, the timeline (68)

Step 3 (line 603):

```python
    # 3. record
    record_dt, channels, record_file_time_s = read_record(args.record)
```

Step 4 (lines 613–651). `shift_s` turns the record's own seconds into file time for what is
given and printed (decision 4); it is 0 for every other record, so nothing else changes:

```python
    # 4. timeline: anchor on the first run, walk the runs, fit the drift; or --offset-s
    played = [r for r in table if r['end_s']]
    first = played[0]
    y_walk = s_all if s_all is not None else lag_90(eta_travel)    # the probe: decision 6
    rests = [float(b['start_s']) - float(a['end_s']) for a, b in zip(table, table[1:])]
    min_sep = round(min(rests, default=10 * run_period(first)) / dt)
    shift_s = record_file_time_s or 0.0     # record seconds + shift_s = file time (TODO 68)
    walked: Timeline | None = None
    if args.offset_s is not None:
        a_k, how = args.offset_s - shift_s, '--offset-s'
        own = None
        ...                                 # unchanged
        eps_fit = own
    else:
        if record_file_time_s is not None:  # the record is on the file's time: no search
            anchor_s = -record_file_time_s
            how = f'from the record\'s {FILE_TIME_COLUMN} (play_dat\'s file t0)'
        else:
            if s_all is not None:
                anchor_s, quality = anchor_from_stroke(x_file, s_all, dt, first, min_sep)
                how = 'from the stroke'
            else:
                anchor_s, quality = anchor_from_envelopes(x_file, eta_travel, dt, first,
                                                          run_period(first), min_sep)
                how = 'from the envelopes'
            how += (f"; anchor the only match, run {first['run']}" if np.isinf(quality)
                    else f"; anchor {quality:.1f}x the next, run {first['run']}")
            if quality < MATCH_MIN:
                raise ValueError(f'anchor {anchor_s:.1f} s ({how}): an unclear match, below '
                                 f'{MATCH_MIN}x; give --offset-s')
        try:
            pieces_walked = walk(x_file, y_walk, dt, played, anchor_s)
        except ValueError as error:
            if record_file_time_s is None:
                raise
            raise ValueError(f"{error}. The record is on the file's time, so the RPi4's clock "
                             "is probably off the RPi5's: compare `chronyc tracking` on both"
                             ) from error
        if not any(k == args.run for k, _, _, _ in pieces_walked):
            raise ValueError(f'run {args.run} is not inside the record (it stops at '
                             f'{len(eta_all) * dt + shift_s:.1f} s)')
        walked = fit_timeline(pieces_walked)
        a_k = walked.a[args.run]
        eps_fit = walked
```

Step 9, the printed offsets (lines 739 and 744):

```python
        f"offset       {a_k + shift_s:.3f} s at the run's start ({how})",
```

```python
            'runs         at each start [s]: ' + ' '.join(f'{walked.a[k] + shift_s:.3f}'
                                                      for k in runs),
```

`--offset-s`'s help (line 783): "this run's start in the record less its file time (on a
`file_time_s` record: how late it started on the file); skips the walk".

`late_by_run()` takes differences of `walked.a`, so `shift_s` cancels there; `on_file_time()`,
`check_still()` and step 5 keep `a_k` in the record's own seconds and need no change. With the
lead kept (69), step 5's `n_before` reaches the full 10 s.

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
   `read_catman_ascii()` returns `None`.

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
