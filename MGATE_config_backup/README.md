## Ladertanken: gateway and drive parameter backups

The ladertanken MGate 5101 (`192.168.1.70`) configuration, exported from MGate Manager, and both
drives' parameters, exported from IndraWorks. To restore the gateway: MGate Manager, *Import*,
then check the settings below against it. To restore a drive: IndraWorks, load the `.par`.

| File | Date | State |
|---|---|---|
| `Mgate_backup_Ladertanken_2026_12_08.dat` | 2026-12-08 | Both rigs on the daisy chain, working together |
| `Ladertanken_wavemaker_2026_12_08.par` | 2026-12-08 | The wavemaker drive, as run since 2026-11-13 |
| `Ladertanken_Oscillator_2026_12_08.par` | 2026-12-08 | The vertical oscillator's drive, P-0-4088 = 0x0028 (set that morning) |

The 2026-11-11 gateway backup this replaces:
`git show 1284ef0:MGATE_config_backup/mgate_ladertanken_both_rigs_2026-11-11_wm_fault_0x0002.dat`.

### The drives' zero, limits and stop settings (from the 2026-12-08 `.par` files)

| | Wavemaker (MPB-04, MSK071E) | Vertical oscillator (MPB-05, MSK050C) |
|---|---|---|
| PROFIBUS address (P-0-4025) | 2 | 3 |
| Position scaling | rotary, degrees | linear, mm; feed constant 20 mm/rev |
| Zero: reference offset S-0-0150 / reference distance S-0-0052 | 0 / 0.0001° | 0 / 0 mm |
| Position limits S-0-0049 / S-0-0050 | +500° / −550° | +211 / −211 mm |
| Velocity limit S-0-0091 | 5000 rpm | 96 000 mm/min (1.6 m/s) |
| Acceleration limit S-0-0138 | 10 000 rad/s² | 20 000 mm/s² |
| Positioning jerk S-0-0193 | 10 000 rad/s³ | 3000 mm/s³ (3 m/s³, Test 5) |
| Drive Halt jerk S-0-0349 | 0 | 100 mm/s³ (0.1 m/s³; open: COMMISSIONING.md, *Vertical oscillator*) |
| Best possible deceleration P-0-0119 | 0 | 0 |
| On a PROFIBUS failure, P-0-4088 | 0x0000: an error (F4009) | 0x0028: an error (F4009) |
| Position window S-0-0057 | 0.1° | 0.1 mm |

The controller's own limits are tighter and come from `wavemakers.yaml` / `oscillator.yaml`.

The gateway's settings (COMMISSIONING.md, *Vertical oscillator*; read from the gateway on
2026-11-11, not changed since; the `.dat` is binary and not checked against this table):

| Slave | Drive | User parameters | Modules | Input / output bytes (registers) | Output fault timeout | Output fault value |
|---|---|---|---|---|---|---|
| 2 | Wavemaker (MPB-04) | `80 00 08` | ParamCh not used ×2, Input 7 Words, Output 6 Words | 0-13 / 0-11 (0 / 0) | 500 ms | `00 02`, then `00`: control word `0x0002`, operating mode without torque (TODO 48, fixed 2026-11-11) |
| 3 | Vertical oscillator (MPB-05) | `C0 00 08` (Fail_Safe) | the same | 14-27 / 12-23 (7 / 6) | 500 ms | all `00` |

Keep in mind:
- The MGate assigns each slave's bytes when the slave is added and never moves them. Add slave 2
  first, then 3; a re-added slave also loses its user parameters and fault value.
- The scan fills user parameters from the old GSD (`80 00 08`); slave 3 needs `C0 00 08` typed in.
- Saving a configuration restarts the gateway; the wavemaker drive then shows F4009 (bus failure)
  once: clear it in IndraWorks before starting its service. Since 2026-12-08 (P-0-4088 = 0x0028)
  the vertical oscillator's drive does the same.
- "holding_torque" in the file name: after a stop the wavemaker drive stays in operating mode
  (A0012), but **without** torque; the flap is free and falls to its rest.
