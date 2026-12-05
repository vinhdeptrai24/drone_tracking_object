# Run and Flight-Log Archive

This directory holds historical evidence from development flights and tracker
runs. It is kept in the repository as experimental data for the thesis; it is
not required to run the application.

| Entry | Content |
|---|---|
| `track-20261201-142642.csv` | Per-frame tracker log (state, centroid, error, commands, FPS) |
| `test1/track-20261201-161620.csv` | Earlier browse/tracking run |
| `logs/0000000*.BIN` | ArduPilot dataflash logs downloaded from the FC |
| `logs/00000001-timeseries.csv` | Decoded time series from `00000001.BIN` |
| `logs/log-00000005.bin` | Partial/retried download of log 5 |
| `logs/log-00000005-timeseries.csv` | Decoded time series for log 5 |

`00000006.BIN` is a zero-byte failed download and has no analytical value.

New recordings and flight logs are **not** committed: `.gitignore` excludes
`track-*.csv`, `*.mp4`, and `logs/*.BIN`/`*.bin` under this directory. Keep new
evidence locally or archive it outside Git.

## Analysing a flight log

```bash
cd ..                       # drone/object_tracking
.venv/bin/python tools/diag_log.py runs/logs/00000001.BIN --csv
```

Or download the newest log from the FC and analyse it in one step:

```bash
.venv/bin/python tools/diag_log.py --download --csv --out runs/logs
```

## Analysing a tracker run

The CSV columns are:

```
t, frame, state, cx, cy, err_x, err_y, size_frac, yaw_rate, forward, fps
```

`state` is `BROWSE`, `TRACKING`, or `LOST`. `err_x`/`err_y` are normalized to
±1 at the frame edge; `size_frac` is bbox height / frame height. Plot these
against `t` to characterise tracking latency, error, and loss events.
