# Sketches

A sketch is the design of a change before it is coded: the problem, the decisions, the code to
write (with the lines around it), the tests and the check on the laptop or the rig. Each starts
with a status line. Once its item is done and checked, the sketch is retired: deleted, and read
from then on with `git show <commit>:<file>` (the commit before it was deleted; before
2026-12-07 sketches were at the repository's top level, so give the file name without
`sketches/`).

What to do with each, as of 2026-12-07 (item numbers are [TODO.md](../TODO.md)'s):

| Sketch | Items | What to do with the sketch |
|---|---|---|
| [probe_calibration_sketch.md](probe_calibration_sketch.md) | 72 | Coded; retire after today's `wp1_cal.bin` |
| [controller_fixes_sketch.md](controller_fixes_sketch.md) | B1: 29–32 done, 56, 55, 45 next (`controller_fixes`, `1245f3e`) | Retire after B1's rig check (section 5) |
| [remaining_items_sketch.md](remaining_items_sketch.md) | 19, 45, 49, 52, 55, 56, 60, 61, 65; 58's CI | Keep; retire once its open items are done or moved |
| [oscillator_centre_sketch.md](oscillator_centre_sketch.md) | 54 | Retire after its *Check on the rig* |
| [wave_probe_sketch.md](wave_probe_sketch.md) | 77, 78 | Keep for 77, 78 and B6 |
| [go_to_position_sketch.md](go_to_position_sketch.md) | *Go to position* (B2) | Keep; checked against `e7bd79b` |
| [gain_estimation_sketch.md](gain_estimation_sketch.md) | 79 (B4) | Check again against the code before starting (last 2026-11-18; 68 changed `analyse`) |
| [drive_correction_sketch.md](drive_correction_sketch.md) | B5 | The same check |
| [rig_agnostic_config_sketch.md](rig_agnostic_config_sketch.md) | *Rig-agnostic configuration* | Check *Today* against the code before starting (after B1) |
| [package_split_sketch.md](package_split_sketch.md) | 71 | Check the imports again before starting (after 61) |
| [trigger_output_sketch.md](trigger_output_sketch.md) | *Trigger output* | Answer its open questions with the lab's acquisition |

Retired 2026-12-07 (76), read them with `git show 97e32cf:<file>`: `catman_bin_sketch.md` (70,
done), `probe_file_time_sketch.md` (68, 69, done), `oscillator_gain_sketch.md` (dropped
2026-12-02; the measured stroke loss is in [COMMISSIONING.md](../COMMISSIONING.md), Tests 5–7).
