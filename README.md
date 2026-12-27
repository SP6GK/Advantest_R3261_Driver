# Advantest R3261 Python Driver

A Python driver for the **Advantest R3261** spectrum analyzer over GPIB. It wraps the instrument's classic (non-SCPI) Advantest commands in an easy-to-read Python class:

```python
from advantest_R3261 import R3261

with R3261("/dev/ttyUSB0", address=8) as sa:
    sa.set_center_freq(1e9)
    sa.set_span(20e6)
    sa.set_ref_level(-20)
    sa.take_sweep()
    freqs, levels = sa.get_trace_xy("A")   # numpy arrays: Hz, dBm
    sa.peak_search()
    print(sa.get_marker_freq(), sa.get_marker_level())
```

It supports **Prologix GPIB-USB** controllers directly through pyserial, with no VISA install needed. It also works with **VISA** GPIB interfaces (NI, Keysight, linux-gpib) through pyvisa.

<!-- Add a screenshot: python3 demo_plot_spectrum.py --save docs/spectrum_demo.png --no-show
![Spectrum plot](docs/spectrum_demo.png) -->

## Status

Tested on a real R3261 through a Prologix GPIB-USB Controller (firmware 6.107) on Linux. The only manual I had was for the related **R3132 series**, so the command set was checked against the instrument one command at a time. Methods fall into three groups:

| | |
|---|---|
| **Verified on hardware** | center / span / start / stop frequency, RBW, VBW, reference level, attenuation, sweep time, dB/div, auto flags (`BA? VA? AA? AS?`), frequency offset, reference offset, peak search, marker frequency and level, binary trace readout, trace scaling to dBm |
| **Written from the R3132 manual, not yet verified** | trigger, detector, trace modes (max/min hold, averaging), counter, channel power / OBW, save/recall, title, calibration |
| **Known not to work on the R3261** | `*IDN?`, `*STB?`, `AUNITS?`, `TP?`, `DET?`, `ERRNO?`, `OPREVT?`, single sweep (`SNGLS`/`SI`), `TS` waiting for the end of a sweep |

Reports from other R3261 / R3361 / R3265 owners are welcome. Please open an issue saying which commands work on your unit.

## Requirements

- Python 3.8+
- `numpy`
- `pyserial` (for a Prologix adapter), **or** `pyvisa` plus a VISA backend (for other GPIB interfaces)
- `matplotlib` (only for the demo)

```bash
pip install numpy pyserial matplotlib
# or, for VISA interfaces:
pip install numpy pyvisa pyvisa-py matplotlib
```

On Linux, your user needs access to the serial port:

```bash
sudo usermod -aG dialout $USER   # log out and back in afterwards
```

## Hardware setup

1. Connect the GPIB-USB adapter to the analyzer's GPIB port and to your PC.
2. Find the port. A Prologix adapter shows up as an FTDI serial device (`0403:6001`):
   ```bash
   ls /dev/serial/by-id/      # e.g. usb-Prologix_Prologix_GPIB-USB_Controller_...
   ```
3. Look up the analyzer's GPIB address on its front panel. The examples use **8**.

> **Note:** A Prologix adapter is *not* a VISA device. If you get
> `ValueError: Could not locate a VISA implementation`, pass the serial port
> (`"/dev/ttyUSB0"`, `"COM3"`) instead of a `GPIB0::8::INSTR` string.

### Connecting

```python
from advantest_R3261 import R3261

sa = R3261("/dev/ttyUSB0", address=8)          # Prologix on Linux
sa = R3261("COM3", address=8)                  # Prologix on Windows
sa = R3261("GPIB0::8::INSTR")                  # VISA GPIB interface
sa = R3261("GPIB0::8::INSTR", visa_library="@py")   # pyvisa-py backend
```

Quick connection test, which prints the identification string and current settings:

```bash
python3 advantest_R3261.py /dev/ttyUSB0 --address 8
```

## Demo: plot the spectrum

[`demo_plot_spectrum.py`](demo_plot_spectrum.py) reads trace A and plots it with matplotlib. The plot uses the same vertical scale as the analyzer screen and marks the peak.

```bash
python3 demo_plot_spectrum.py                          # 1 GHz center, 20 MHz span, RL -20 dBm
python3 demo_plot_spectrum.py --center 100e6 --span 50e6 --ref -10
python3 demo_plot_spectrum.py --keep                   # don't change analyzer settings
python3 demo_plot_spectrum.py --live                   # refresh until the window is closed
python3 demo_plot_spectrum.py --save plot.png --csv data.csv --no-show
```

Without `--keep`, the demo changes the analyzer's center frequency, span, reference level and RBW, and leaves them changed.

## API overview

All frequencies are in Hz, times in seconds and levels in dBm. Passing `None` to a setter selects **AUTO** where the instrument supports it, e.g. `set_rbw(None)`.

| Area | Methods |
|---|---|
| Identification / system | `idn()`, `get_identity()`, `reset()`, `device_clear()`, `local()`, `is_supported(query)`, `write(cmd)`, `query(cmd)` |
| Frequency | `set/get_center_freq`, `set/get_span`, `set/get_start_freq`, `set/get_stop_freq`, `set_freq_range`, `set_full_span`, `set_zero_span`, `set/get_cf_step`, `set/get_freq_offset` |
| Level | `set/get_ref_level`, `set/get_attenuation`, `get_attenuation_auto`, `set/get_scale` (dB/div), `set/get_ref_offset` |
| Bandwidth | `set/get_rbw`, `get_rbw_auto`, `set/get_vbw`, `get_vbw_auto`, `set_all_auto` |
| Sweep | `set/get_sweep_time`, `get_sweep_time_auto`, `take_sweep()` |
| Trace | `get_trace_xy()`, `get_trace()`, `get_trace_raw()`, `get_frequency_axis()`, `raw_to_level()`, `get_trace_mode()` |
| Marker | `set_marker`, `set_delta_marker`, `marker_off`, `get_marker_mode`, `get_marker_freq`, `get_marker_level`, `get_marker`, `peak_search`, `next_peak`, `min_search`, `marker_to_center`, `marker_to_ref_level`, `peak_to_center`, `peak_to_ref_level` |
| Convenience | `configure(center_hz=..., span_hz=..., rbw_hz=..., ref_level=...)`, `get_settings()` |

The class also has methods for trigger, detector, averaging, counter and power measurements, and save/recall. These come from the R3132 manual and are not yet verified on the R3261 (see [Status](#status)).

### Reading a trace

```python
sa.take_sweep()                         # wait until the trace holds a complete sweep
freqs, levels = sa.get_trace_xy("A")    # 701-point numpy arrays
peak = levels.argmax()
print(f"{freqs[peak]/1e6:.3f} MHz  {levels[peak]:.1f} dBm")

freqs.tolist(), levels.tolist()         # plain Python lists if you prefer
```

## R3261 protocol notes

These were measured on the instrument and differ from the R3132-series manual. They are useful if you extend the driver:

- **Numeric replies carry a header.** For example `CF  0000001.3000E+9`, `SW  0050E-3`, `REB  000000.0E+0` (reply to `RL?`), `0,FO  000000000000E+0` (reply to `FO?`). The driver strips it.
- **Unknown queries are ignored silently.** The analyzer then re-sends its *previous* reply. `is_supported("XX?")` detects this by sending `CF?` first and comparing the replies.
- **Busy instrument → stale replies.** While the analyzer is processing a command (a span change takes about 0.5 s), it does not answer a serial poll, and a read returns its old output. The Prologix transport waits for a serial-poll answer before every read.
- **Trace data:** `TBA?` / `TBB?` return **701 points × 2 bytes, big-endian**, followed by CR LF. ASCII `TAA?` sends one point per message, which is too slow to be practical.
- **Trace scale:** raw `0` = bottom of the screen, `400` = reference level. The screen covers **80 dB at 10 dB/div** and 10 × dB/div at 5, 2 and 1 dB/div. Calibrated against the analyzer's marker; the trace and the marker agree within about 0.1 dB.
- **Noise near the bottom of the screen** shows up as every other point being `0`. That is the normal (rosenfell) detector's minimum values being clipped, not a data error.
- **No working single sweep or sweep-complete signal was found.** `take_sweep()` therefore waits 2 × sweep time in continuous mode.

## Tests

The offline tests use a fake instrument, partly fed with replies recorded from a real R3261, so no hardware is needed:

```bash
python3 test_advantest_R3261.py      # or: python3 -m pytest -q
```

## Files

| File | Purpose |
|---|---|
| `advantest_R3261.py` | The `R3261` driver class |
| `prologix.py` | Prologix GPIB-USB transport (pyvisa-like interface over pyserial) |
| `demo_plot_spectrum.py` | matplotlib spectrum plot demo |
| `test_advantest_R3261.py` | Offline unit tests |

## Disclaimer

This is an independent project. It is not affiliated with or endorsed by Advantest or Prologix. Use at your own risk.
