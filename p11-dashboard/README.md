# Dashboard (`p11-dashboard`)

The dashboard reads the binary sample stream defined in
`../p02-serial-protocol/SPEC.md`, decodes it with the unchanged
`../p02-serial-protocol/spec_decoder.py`, and shows live plots and link
health. All testing uses simulated data.

## Run

```
python dashboard_gui.py --source stdin
python dashboard_gui.py --source tcp:127.0.0.1:5555 --window 10 --refresh 30
python dashboard_gui.py --source stdin --no-gui
python tools/demo.py --pps 100 --duration 60
```

Options:

- `--source stdin|tcp:HOST:PORT`: byte input (default `stdin`).
- `--window SECONDS`: plot window (default 10 s).
- `--pps-window SECONDS`: sliding window for the packets-per-second value
  (default 1.0 s).
- `--refresh HZ`: display refresh rate (default 30 Hz).
- `--no-gui`: print one statistics line per second, then the summary.
- `--offscreen`: use the Qt offscreen platform.
- `--exit-on-eof`: close the window when the input stream ends.

## Closing the window

Closing the window stops the dashboard. Any input still in the pipe or
socket that was not read yet is discarded. The summary line is printed at
exit with the counts decoded so far. If you need every byte, let the input
stream end with `--exit-on-eof`, or check the sender's manifest.

## Status panel

The status panel shows the six decoder counters (`OK`, `BAD_COBS`,
`BAD_LENGTH`, `BAD_TYPE`, `BAD_CRC`, `OVERFLOW`), the total sequence gaps,
the packets per second, the last decoded sample, and the input status line.
The input status line reads `reading` while the reader runs, `input ended`
at end of stream, or `reader error: <message>` on a reader failure. The
same text is in the `SUMMARY_JSON` line as `reader_status`.

## Measurement tools

- `tools/measure_gui.py`: clean and fault runs with lag, pps error, render
  time, CPU, and a step test.
- `tools/pps_analysis.py`: 2000 and 3000 pps runs with per-second CSV rows
  for displayed pps, true decoded packets, feeder bytes, and longest read
  gap, for `--pps-window` 1.0 and 5.0.

## Files

- `dashboard_core.py`: sources, decoder wrapper, counters, buffers.
- `dashboard_gui.py`: PySide6/pyqtgraph window, headless mode, summary.
- `tools/demo.py`: real-time paced demo with a visible window.
- `tests/test_core.py`, `tests/test_gui.py`: unit and offscreen GUI tests.
- `DASHBOARD_SPEC.md`: dashboard specification and success criteria.
- `docs/machine.txt`: machine and package versions.
- `requirements.txt`: exact direct package versions.
