"""
Python driver for Advantest spectrum analyzers using the "classic" Advantest
GPIB command set (non-SCPI two/three-letter codes such as ``CF``, ``SP``, ``RB``).

Written for the Advantest R3261 but based on the command tables of the
*R3132 Series Spectrum Analyzer Operation Manual* (R3132/R3132N/R3162/R3172/
R3182, chapter 4 "Remote Programming").  The R3261 belongs to an older
generation that uses the same style of codes, but individual commands may be
missing or behave differently.  Every method is a thin wrapper around one or
two GPIB codes, so if something does not work on your unit, compare the code
used in the method with the R3261 manual and adjust it, or use
:meth:`R3261.write` / :meth:`R3261.query` directly.

Command syntax summary (manual chapter 4.2.6 / 4.2.7):
    * ``<HEADER> <data>[unit]``, e.g. ``CF 100MZ``, ``RL -20DB``, ``SW 50MS``
    * queries: ``<HEADER>?`` e.g. ``CF?`` -> ``+1.000000000000E+08``
    * multiple commands may be joined with ``;``
    * units: HZ KZ MZ GZ | DB | SC MS US | VOLT MV UV NV | MW | MA | PER %
    * ON/OFF and AUTO/MANUAL states are returned as ``1`` / ``0``
    * frequencies are returned in Hz, times in s, levels in the current
      display unit (see :meth:`R3261.set_level_unit`)

Requirements: ``pyvisa`` (+ a VISA backend: NI-VISA, Keysight IO Libraries, or
``pyvisa-py`` with ``gpib-ctypes``/linux-gpib for a USB-GPIB adapter) and
``numpy``.

Example
-------
>>> from advantest_R3261 import R3261
>>> with R3261("GPIB0::8::INSTR") as sa:
...     print(sa.idn())
...     sa.set_center_freq(100e6)
...     sa.set_span(10e6)
...     sa.set_rbw(30e3)
...     sa.set_ref_level(0)
...     freqs, levels = sa.get_trace_xy("A", take_sweep=True)
...     sa.peak_search()
...     print(sa.get_marker_freq(), sa.get_marker_level())
"""

from __future__ import annotations

import re
import time
from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

try:
    import pyvisa
except ImportError:  # allow importing the module (e.g. for docs/tests) without pyvisa
    pyvisa = None


__all__ = ["R3261", "R3261Error"]


class R3261Error(Exception):
    """Raised for invalid arguments or unexpected instrument responses."""


class R3261:
    """Advantest R3261 (classic Advantest GPIB codes) spectrum analyzer driver.

    Parameters
    ----------
    resource:
        VISA resource string (e.g. ``"GPIB0::8::INSTR"``) **or** an already
        opened pyvisa resource object.  If omitted, ``GPIB<board>::<address>::INSTR``
        is used.
    address:
        GPIB primary address (set on the analyzer under CONFIG -> GPIB).
    board:
        GPIB board / interface index of the USB-GPIB adapter.
    timeout_ms:
        VISA I/O timeout in milliseconds.
    visa_library:
        Passed to :class:`pyvisa.ResourceManager`, e.g. ``"@py"`` for pyvisa-py.
    reset:
        If True, send a preset (``IP``) after connecting.
    """

    # -- constants from the manual -------------------------------------------------
    # Trace scaling measured on the R3261 against its own marker (-33.5 dBm test
    # signal, RL and dB/div varied). The R3132 manual values (1792..14592) do NOT apply.
    #: Raw trace value of the bottom of the screen (values below are clipped to 0)
    TRACE_BOTTOM = 0
    #: Raw trace value of the top graticule line (= reference level)
    TRACE_TOP = 400
    #: Number of vertical graticule divisions
    DIVISIONS = 10

    @staticmethod
    def screen_range_db(db_per_div: float) -> float:
        """dB covered by the full screen height: 80 dB at 10 dB/div (measured),
        otherwise 10 x dB/div."""
        return 80.0 if db_per_div == 10 else 10.0 * db_per_div

    _DB_PER_DIV = {0: 10.0, 1: 5.0, 2: 2.0, 3: 1.0}  # DD? response -> dB/div
    _LEVEL_UNITS = {0: "dBm", 1: "dBmV", 2: "dBuV", 5: "V", 6: "W"}  # AUNITS?
    _LEVEL_UNIT_CODES = {"DBM": "DBM", "DBMV": "DBMV", "DBUV": "DBUV", "V": "V", "W": "W"}
    _TRACE_MODES = {"WRITE": "W", "VIEW": "V", "BLANK": "B"}
    _TRACE_MODE_NAMES = {0: "WRITE", 1: "VIEW", 2: "BLANK", 3: "MAXHOLD",
                         4: "MINHOLD", 5: "AVERAGE", 6: "POWER_AVERAGE"}
    _DETECTORS = {"NORMAL": "NRM", "POSITIVE": "POS", "NEGATIVE": "NEG", "SAMPLE": "SMP"}
    _DETECTOR_NAMES = {0: "NORMAL", 1: "POSITIVE", 2: "NEGATIVE", 3: "SAMPLE"}
    _TRIGGER_SOURCES = {"FREE": "FREE", "LINE": "LINE", "VIDEO": "VIDEO",
                        "EXT": "EXT", "TVV": "TVV", "TVH": "TVH"}
    _TRIGGER_NAMES = {0: "FREE", 1: "LINE", 2: "VIDEO", 3: "TVV", 4: "TVH", 5: "EXT"}
    _COUNTER_RES = {1e3: "CN0", 100.0: "CN1", 10.0: "CN2", 1.0: "CN3"}

    # Operation status register bits (manual 4.2.8 (3))
    OPR_CALIBRATING = 1 << 0
    OPR_SWEEP_DONE = 1 << 3
    OPR_MEASURE_DONE = 1 << 4
    OPR_AVERAGE_DONE = 1 << 8
    OPR_PRINT_DONE = 1 << 9
    # Status byte bits
    STB_UNCAL = 1 << 0
    STB_MAV = 1 << 4
    STB_ESB = 1 << 5
    STB_MSS = 1 << 6
    STB_OPR = 1 << 7

    def __init__(
        self,
        resource=None,
        address: int = 8,
        board: int = 0,
        timeout_ms: int = 10000,
        visa_library: str = "",
        reset: bool = False,
    ):
        if resource is None:
            resource = f"GPIB{board}::{address}::INSTR"

        self._rm = None
        if isinstance(resource, str) and (resource.startswith("/dev/")
                                          or resource.upper().startswith("COM")):
            # Prologix GPIB-USB controller (serial port), e.g. "/dev/ttyUSB0"
            from prologix import PrologixGPIB
            self.inst = PrologixGPIB(resource, address=address, timeout_ms=timeout_ms)
        elif isinstance(resource, str):
            if pyvisa is None:
                raise ImportError("pyvisa is required: pip install pyvisa")
            self._rm = pyvisa.ResourceManager(visa_library)
            self.inst = self._rm.open_resource(resource)
        else:  # already-open resource (or a test double)
            self.inst = resource

        self.inst.timeout = timeout_ms
        # Instrument terminates responses with CR LF + EOI.
        self.inst.read_termination = "\n"
        self.inst.write_termination = "\n"

        try:
            self.inst.clear()  # GPIB Device Clear: flushes the analyzer's I/O buffers
        except Exception:
            pass

        if reset:
            self.reset()

    # =============================================================================
    # Low level I/O
    # =============================================================================
    def write(self, cmd: str) -> None:
        """Send a raw command string."""
        self.inst.write(cmd)

    def query(self, cmd: str) -> str:
        """Send a raw query and return the stripped response string."""
        return self.inst.query(cmd).strip()

    @staticmethod
    def _parse_number(text: str) -> float:
        """Parse one value, stripping an alphabetic header.

        The R3261 echoes a header in front of numeric replies, e.g.
        ``CF  0000001.3000E+9``, ``REB  000000.0E+0``, ``SW  0050E-3``.
        """
        return float(re.sub(r"^\s*[A-Za-z*]+\s*", "", text).replace(" ", ""))

    def query_float(self, cmd: str) -> float:
        resp = self.query(cmd)
        try:
            # ``FO?``/``RO?`` answer "<on/off>,<header> <value>": take the last field
            return self._parse_number(resp.split(",")[-1])
        except ValueError as exc:
            raise R3261Error(f"Unexpected response to {cmd!r}: {resp!r}") from exc

    def query_int(self, cmd: str) -> int:
        resp = self.query(cmd)
        try:
            return int(round(self._parse_number(resp.split(",")[0])))
        except ValueError as exc:
            raise R3261Error(f"Unexpected response to {cmd!r}: {resp!r}") from exc

    def query_bool(self, cmd: str) -> bool:
        return self.query_int(cmd) != 0

    def query_floats(self, cmd: str) -> List[float]:
        resp = self.query(cmd)
        try:
            return [self._parse_number(x) for x in resp.replace(";", ",").split(",") if x.strip()]
        except ValueError as exc:
            raise R3261Error(f"Unexpected response to {cmd!r}: {resp!r}") from exc

    def is_supported(self, query: str) -> bool:
        """Check whether the analyzer answers a query.

        The R3261 silently ignores unknown queries and then re-sends its previous
        output, so the query is bracketed by ``CF?`` and the replies are compared.
        """
        reference = self.query("CF?")
        answer = self.query(query)
        return answer != reference

    @staticmethod
    def _num(value: float) -> str:
        """Format a number compactly without losing precision (no exponent)."""
        text = f"{float(value):.12f}".rstrip("0").rstrip(".")
        return text if text not in ("", "-0") else "0"

    def _freq(self, hz: float) -> str:
        return f"{self._num(hz)}HZ"

    def _time(self, seconds: float) -> str:
        return f"{self._num(seconds)}SC"

    def _db(self, value: float) -> str:
        return f"{self._num(value)}DB"

    @staticmethod
    def _onoff(state: bool) -> str:
        return "ON" if state else "OFF"

    @staticmethod
    def _trace_letter(trace: str) -> str:
        t = str(trace).upper()
        if t not in ("A", "B"):
            raise R3261Error("trace must be 'A' or 'B'")
        return t

    def close(self) -> None:
        """Return the analyzer to local mode and close the VISA session."""
        try:
            self.local()
        except Exception:
            pass
        try:
            self.inst.close()
        finally:
            if self._rm is not None:
                self._rm.close()

    def __enter__(self) -> "R3261":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<R3261 {getattr(self.inst, 'resource_name', self.inst)!s}>"

    # =============================================================================
    # Identification / system
    # =============================================================================
    def idn(self) -> str:
        """Identification string, like ``*IDN?``.

        The R3261 does not implement ``*IDN?`` (it re-sends its previous reply),
        so in that case a string is built from what can be read:
        ``ADVANTEST,R3261,,<CF=...>`` - enough to confirm the link works.
        """
        reference = self.query("CF?")
        answer = self.query("*IDN?")
        if answer != reference and "," in answer:
            return answer
        return f"ADVANTEST,R3261,,no *IDN? support (CF={self._parse_number(reference):.6g} Hz)"

    def get_identity(self) -> Dict[str, str]:
        """``*IDN?`` parsed into ``manufacturer``, ``model``, ``serial``, ``revision``."""
        parts = [p.strip() for p in self.idn().split(",")]
        parts += [""] * (4 - len(parts))
        return dict(zip(("manufacturer", "model", "serial", "revision"), parts[:4]))

    def reset(self) -> None:
        """Preset the analyzer (``IP``)."""
        self.write("IP")

    def device_clear(self) -> None:
        """GPIB Device Clear (clears I/O buffers, aborts pending commands)."""
        self.inst.clear()

    def clear_status(self) -> None:
        """Clear the status byte and event registers (``*CLS``)."""
        self.write("*CLS")

    def self_test(self) -> int:
        """Run the self test (``*TST?``); returns error number (0 = pass)."""
        return self.query_int("*TST?")

    def get_error(self) -> int:
        """Last error number (``ERRNO?``); 0 means no error."""
        return self.query_int("ERRNO?")

    def local(self) -> None:
        """Return the front panel to local control (GPIB GTL)."""
        if hasattr(self.inst, "local"):  # Prologix transport
            self.inst.local()
            return
        try:
            from pyvisa.constants import RENLineOperation
            self.inst.control_ren(RENLineOperation.address_gtl)
        except Exception:
            pass

    def set_display(self, on: bool) -> None:
        """Turn screen annotation on/off (``ANNOT``). Off speeds up GPIB control."""
        self.write(f"ANNOT {self._onoff(on)}")

    def get_display(self) -> bool:
        return self.query_bool("ANNOT?")

    def set_title(self, text: str) -> None:
        """Set the on-screen title label (``LON``)."""
        self.write(f"LON /{text}/")

    def clear_title(self) -> None:
        self.write("LOF")

    def set_reference_source(self, external: bool) -> None:
        """Select internal (``RFI``) or external (``RFE``) 10 MHz reference."""
        self.write("RFE" if external else "RFI")

    def get_reference_source(self) -> str:
        return "EXT" if self.query_int("FREF?") else "INT"

    def calibrate(self) -> None:
        """Run the full automatic calibration (``CLALL``). Takes a while."""
        self.write("CLALL")

    def save_state(self, register: int) -> None:
        """Save settings into register 0..99 (``SVn``)."""
        self.write(f"SV{int(register)}")

    def recall_state(self, register: int) -> None:
        """Recall settings from register 0..99 (``RCn``)."""
        self.write(f"RC{int(register)}")

    # =============================================================================
    # Frequency
    # =============================================================================
    def set_center_freq(self, hz: float) -> None:
        """Center frequency in Hz (``CF``)."""
        self.write(f"CF {self._freq(hz)}")

    def get_center_freq(self) -> float:
        return self.query_float("CF?")

    def set_span(self, hz: float) -> None:
        """Frequency span in Hz (``SP``). 0 Hz selects zero span."""
        self.write(f"SP {self._freq(hz)}")

    def get_span(self) -> float:
        return self.query_float("SP?")

    def set_start_freq(self, hz: float) -> None:
        """Start frequency in Hz (``FA``)."""
        self.write(f"FA {self._freq(hz)}")

    def get_start_freq(self) -> float:
        return self.query_float("FA?")

    def set_stop_freq(self, hz: float) -> None:
        """Stop frequency in Hz (``FB``)."""
        self.write(f"FB {self._freq(hz)}")

    def get_stop_freq(self) -> float:
        return self.query_float("FB?")

    def set_freq_range(self, start_hz: float, stop_hz: float) -> None:
        """Convenience: set start and stop frequency."""
        self.set_start_freq(start_hz)
        self.set_stop_freq(stop_hz)

    def set_full_span(self) -> None:
        self.write("FS")

    def set_zero_span(self) -> None:
        self.write("ZS")

    def set_last_span(self) -> None:
        self.write("LS")

    def set_cf_step(self, hz: Optional[float]) -> None:
        """Center-frequency step size; ``None`` selects AUTO (``CS`` / ``CA``)."""
        if hz is None:
            self.write("CA")
        else:
            self.write(f"CS {self._freq(hz)}")

    def get_cf_step(self) -> float:
        return self.query_float("CS?")

    def get_cf_step_auto(self) -> bool:
        return self.query_bool("CA?")

    def set_freq_offset(self, hz: Optional[float]) -> None:
        """Frequency offset in Hz; ``None`` turns the offset off (``FO``)."""
        if hz is None:
            self.write("FO OFF")
        else:
            self.write(f"FO ON,{self._freq(hz)}")

    def get_freq_offset(self) -> float:
        return self.query_float("FO?")

    def get_freq_offset_enabled(self) -> bool:
        return self.query_bool("FOON?")

    # =============================================================================
    # Level / amplitude
    # =============================================================================
    def set_ref_level(self, level: float) -> None:
        """Reference level in the current display unit (``RL``)."""
        self.write(f"RL {self._db(level)}")

    def get_ref_level(self) -> float:
        return self.query_float("RL?")

    def set_attenuation(self, db: Optional[float]) -> None:
        """Input attenuator in dB; ``None`` selects AUTO (``AT`` / ``AA``)."""
        if db is None:
            self.write("AA")
        else:
            self.write(f"AT {self._db(db)}")

    def get_attenuation(self) -> float:
        return self.query_float("AT?")

    def get_attenuation_auto(self) -> bool:
        return self.query_bool("AA?")

    def set_scale(self, db_per_div: float) -> None:
        """Log scale in dB/div: 10, 5, 2 or 1 (``DD``)."""
        if db_per_div not in (10, 5, 2, 1):
            raise R3261Error("db_per_div must be 10, 5, 2 or 1")
        self.write(f"DD {self._db(db_per_div)}")

    def get_scale(self) -> float:
        """Log scale in dB/div."""
        code = self.query_int("DD?")
        try:
            return self._DB_PER_DIV[code]
        except KeyError as exc:
            raise R3261Error(f"Unexpected DD? response: {code}") from exc

    def set_linear_scale(self) -> None:
        """Switch the vertical axis to linear (``LL1``). Use :meth:`set_scale` to go back to log."""
        self.write("LL1")

    def set_level_unit(self, unit: str) -> None:
        """Display/readout level unit: ``dBm``, ``dBmV``, ``dBuV``, ``V`` or ``W`` (``AUNITS``)."""
        key = unit.upper().replace("µ", "U")
        if key not in self._LEVEL_UNIT_CODES:
            raise R3261Error(f"unit must be one of {list(self._LEVEL_UNITS.values())}")
        self.write(f"AUNITS {self._LEVEL_UNIT_CODES[key]}")

    def get_level_unit(self) -> str:
        code = self.query_int("AUNITS?")
        return self._LEVEL_UNITS.get(code, str(code))

    def set_ref_offset(self, db: Optional[float]) -> None:
        """Reference level offset in dB; ``None`` turns it off (``RO``)."""
        if db is None:
            self.write("RO OFF")
        else:
            self.write(f"RO ON,{self._db(db)}")

    def get_ref_offset(self) -> float:
        return self.query_float("RO?")

    def get_ref_offset_enabled(self) -> bool:
        return self.query_bool("ROON?")

    def set_high_sensitivity(self, on: bool) -> None:
        """Hi-Sens (preamp) mode (``HS``)."""
        self.write(f"HS {self._onoff(on)}")

    def get_high_sensitivity(self) -> bool:
        return self.query_bool("HS?")

    def set_input_impedance(self, ohms: int) -> None:
        """Input impedance 50 or 75 ohm (``OHM50`` / ``OHM75``)."""
        if ohms not in (50, 75):
            raise R3261Error("ohms must be 50 or 75")
        self.write(f"OHM{ohms}")

    def get_input_impedance(self) -> int:
        return 75 if self.query_int("OHM?") else 50

    # =============================================================================
    # Bandwidth
    # =============================================================================
    def set_rbw(self, hz: Optional[float]) -> None:
        """Resolution bandwidth in Hz; ``None`` selects AUTO (``RB`` / ``BA``)."""
        if hz is None:
            self.write("BA")
        else:
            self.write(f"RB {self._freq(hz)}")

    def get_rbw(self) -> float:
        return self.query_float("RB?")

    def get_rbw_auto(self) -> bool:
        return self.query_bool("BA?")

    def set_vbw(self, hz: Optional[float]) -> None:
        """Video bandwidth in Hz; ``None`` selects AUTO (``VB`` / ``VA``)."""
        if hz is None:
            self.write("VA")
        else:
            self.write(f"VB {self._freq(hz)}")

    def get_vbw(self) -> float:
        return self.query_float("VB?")

    def get_vbw_auto(self) -> bool:
        return self.query_bool("VA?")

    def set_all_auto(self) -> None:
        """Couple RBW, VBW, sweep time and attenuator to AUTO (``AL``)."""
        self.write("AL")

    # =============================================================================
    # Sweep
    # =============================================================================
    def set_sweep_time(self, seconds: Optional[float]) -> None:
        """Sweep time in s; ``None`` selects AUTO (``SW`` / ``AS``)."""
        if seconds is None:
            self.write("AS")
        else:
            self.write(f"SW {self._time(seconds)}")

    def get_sweep_time(self) -> float:
        return self.query_float("SW?")

    def get_sweep_time_auto(self) -> bool:
        return self.query_bool("AS?")

    def set_continuous(self) -> None:
        """Continuous sweep mode (``CONTS``)."""
        self.write("CONTS")

    def set_single(self) -> None:
        """Single sweep mode (``SNGLS``)."""
        self.write("SNGLS")

    def is_single(self) -> bool:
        """True if single sweep mode is active (``SWM?`` >= 20)."""
        return self.query_int("SWM?") >= 20

    def restart_sweep(self) -> None:
        """Reset and restart the sweep (``SR``)."""
        self.write("SR")

    def take_sweep(self, sweeps: int = 2, margin: float = 0.2) -> None:
        """Wait until the trace holds data from a complete sweep with the current settings.

        Tested on the R3261: ``TS`` did not block until the sweep ended, so this
        waits ``sweeps`` x sweep time (default 2: the sweep in progress plus one
        full fresh sweep) in continuous mode. Call it after changing settings,
        before reading a trace.
        """
        time.sleep(sweeps * self.get_sweep_time() + margin)

    def single_sweep(self, wait: bool = True, timeout: float = 60.0,
                     poll_interval: float = 0.05) -> None:
        """Start a single sweep and (optionally) wait for the sweep-end status bit.

        Uses the operation status register (``OPR 8``) and polls ``*STB?``
        bit 7, as in manual example VB-18. This is an alternative to
        :meth:`take_sweep` that does not block the GPIB bus.
        """
        self.write(f"OPR {self.OPR_SWEEP_DONE}")
        self.clear_status()
        self.write("SNGLS")
        if wait:
            self.wait_for_status(self.STB_OPR, timeout, poll_interval)

    def wait_for_status(self, stb_mask: int, timeout: float = 60.0,
                        poll_interval: float = 0.05) -> int:
        """Poll ``*STB?`` until ``stb & stb_mask`` is non-zero; returns the status byte."""
        deadline = time.monotonic() + timeout
        while True:
            stb = self.get_status_byte()
            if stb & stb_mask:
                return stb
            if time.monotonic() > deadline:
                raise TimeoutError(f"Status bit mask {stb_mask:#x} not set within {timeout} s")
            time.sleep(poll_interval)

    def get_status_byte(self) -> int:
        """``*STB?``: bit7 OPR summary, bit5 ESB, bit4 MAV, bit0 UNCAL."""
        return self.query_int("*STB?")

    def get_event_status(self) -> int:
        """``*ESR?`` (reading clears it). bit5 command err, bit4 exec err, bit3 device err, bit2 query err."""
        return self.query_int("*ESR?")

    def get_operation_status(self) -> int:
        """Operation status event register (``OPREVT?``), see ``OPR_*`` constants."""
        return self.query_int("OPREVT?")

    def is_uncal(self) -> bool:
        """True if the UNCAL bit of the status byte is set (sweep too fast)."""
        return bool(self.get_status_byte() & self.STB_UNCAL)

    # =============================================================================
    # Trigger
    # =============================================================================
    def set_trigger_source(self, source: str) -> None:
        """Trigger source: ``FREE``, ``LINE``, ``VIDEO``, ``EXT``, ``TVV``, ``TVH`` (``TRGSRC``)."""
        src = source.upper()
        if src not in self._TRIGGER_SOURCES:
            raise R3261Error(f"source must be one of {list(self._TRIGGER_SOURCES)}")
        self.write(f"TRGSRC {self._TRIGGER_SOURCES[src]}")

    def get_trigger_source(self) -> str:
        code = self.query_int("TRGSRC?")
        return self._TRIGGER_NAMES.get(code, str(code))

    def set_trigger_slope(self, positive: bool = True) -> None:
        self.write("TRIGSLP RISE" if positive else "TRIGSLP FALL")

    def set_video_trigger_level(self, percent: int) -> None:
        """Video trigger level in % of screen height (``VI``)."""
        self.write(f"VI {int(percent)}")

    def set_trigger_delay(self, seconds: float) -> None:
        self.write(f"TRGDT {self._time(seconds)}")

    # =============================================================================
    # Trace
    # =============================================================================
    def set_trace_mode(self, mode: str, trace: str = "A") -> None:
        """Trace display mode.

        ``mode``: ``WRITE``, ``VIEW``, ``BLANK``, ``MAXHOLD``, ``MINHOLD``,
        ``AVERAGE`` (uses the count from :meth:`set_average_count`).
        """
        t = self._trace_letter(trace)
        m = mode.upper().replace(" ", "").replace("_", "")
        if m in self._TRACE_MODES:
            self.write(f"{t}{self._TRACE_MODES[m]}")
        elif m == "MAXHOLD":
            self.write(f"{t}MAX ON")
        elif m == "MINHOLD":
            self.write(f"{t}MIN ON")
        elif m in ("AVERAGE", "AVG"):
            self.write(f"{t}AVG ON")
        else:
            raise R3261Error("mode must be WRITE, VIEW, BLANK, MAXHOLD, MINHOLD or AVERAGE")

    def get_trace_mode(self, trace: str = "A") -> str:
        """Returns WRITE / VIEW / BLANK / MAXHOLD / MINHOLD / AVERAGE / POWER_AVERAGE."""
        t = self._trace_letter(trace)
        code = self.query_int(f"T{t}?")
        # Trace A reports a math mode in the "high" digit (e.g. 10..46); keep the low digit.
        return self._TRACE_MODE_NAMES.get(code % 10, str(code))

    def set_average_count(self, count: int, trace: str = "A") -> None:
        """Number of sweeps to average (``AG`` / ``BG``)."""
        t = self._trace_letter(trace)
        self.write(f"{t}G {int(count)}")

    def get_average_count(self, trace: str = "A") -> int:
        t = self._trace_letter(trace)
        return self.query_int(f"{t}G?")

    def set_averaging(self, on: bool, trace: str = "A") -> None:
        """Start/stop video averaging on a trace (``AAVG`` / ``BAVG``)."""
        t = self._trace_letter(trace)
        self.write(f"{t}AVG {self._onoff(on)}")

    def get_averaging(self, trace: str = "A") -> bool:
        t = self._trace_letter(trace)
        return self.query_bool(f"{t}AVG?")

    def set_detector(self, detector: str, trace: str = "A") -> None:
        """Detector: ``NORMAL``, ``POSITIVE``, ``NEGATIVE``, ``SAMPLE`` (``DET`` / ``DETB``)."""
        d = detector.upper()
        if d not in self._DETECTORS:
            raise R3261Error(f"detector must be one of {list(self._DETECTORS)}")
        cmd = "DET" if self._trace_letter(trace) == "A" else "DETB"
        self.write(f"{cmd} {self._DETECTORS[d]}")

    def get_detector(self, trace: str = "A") -> str:
        cmd = "DET?" if self._trace_letter(trace) == "A" else "DETB?"
        code = self.query_int(cmd)
        return self._DETECTOR_NAMES.get(code, str(code))

    def set_trace_points(self, points: int) -> None:
        """Number of trace points: 501 (``TPS``) or 1001 (``TPL``)."""
        if points == 501:
            self.write("TPS")
        elif points == 1001:
            self.write("TPL")
        else:
            raise R3261Error("points must be 501 or 1001")

    #: Trace length of the R3261 (measured: TBA? returns 701 x 2 bytes)
    TRACE_POINTS = 701

    def get_trace_points(self) -> int:
        """Number of trace points. The R3261 has a fixed 701-point trace
        (``TP?`` from the R3132 manual is not supported)."""
        return self.TRACE_POINTS

    def copy_trace_a_to_b(self) -> None:
        self.write("BSTORE")

    def copy_trace_b_to_a(self) -> None:
        self.write("ASTORE")

    def get_trace_raw(self, trace: str = "A", binary: bool = True,
                      points: Optional[int] = None) -> np.ndarray:
        """Read raw trace data (integers, 0 = bottom, 400 = top graticule / ref level).

        Binary mode (``TBA?``/``TBB?``, default) transfers 701 x 2 bytes,
        big-endian, followed by CR LF. ASCII mode (``TAA?``/``TAB?``) sends one
        value per EOI-terminated message, which is very slow over a Prologix
        adapter (one round trip per point).

        Note: the trace is not frozen while reading; call :meth:`take_sweep`
        after changing settings so the data belongs to the new settings.
        """
        t = self._trace_letter(trace)
        n = points or self.get_trace_points()

        if binary:
            # Reply: 2*n bytes big-endian + CR LF. Read exactly the data block;
            # the trailing CR LF is discarded before the next command.
            self.write(f"TB{t}?")
            raw = self.inst.read_bytes(2 * n, break_on_termchar=False)
            data = np.frombuffer(raw[: 2 * n], dtype=">u2").astype(np.int32)
            if hasattr(self.inst, "read_raw") and not hasattr(self.inst, "adapter_query"):
                try:  # VISA: consume the trailing CR LF
                    self.inst.read_raw()
                except Exception:
                    pass
        else:
            self.write(f"TA{t}?")
            values = []
            # Data arrives as n lines "DDDDD\r\n"; a single read may contain one or all of them.
            while len(values) < n:
                chunk = self.inst.read()
                values.extend(int(v) for v in chunk.replace(",", " ").split())
            data = np.asarray(values[:n], dtype=np.int32)

        if data.size != n:
            raise R3261Error(f"Expected {n} trace points, got {data.size}")
        return data

    def raw_to_level(self, raw: Union[Sequence[int], np.ndarray],
                     ref_level: Optional[float] = None,
                     db_per_div: Optional[float] = None,
                     linear: bool = False) -> np.ndarray:
        """Convert raw trace counts to levels.

        Log scale: ``level = RL - (400 - raw) / 400 * screen_range_db(dB/div)``
        (in the current display unit, e.g. dBm). Values at the screen bottom
        (raw 0) mean "at or below the bottom of the display".

        Linear scale (``linear=True``, not verified on the R3261):
        ``value = RL * raw / 400``, RL in the linear unit (V or W).
        """
        raw = np.asarray(raw, dtype=float)
        rl = self.get_ref_level() if ref_level is None else ref_level
        if linear:
            return rl * (raw - self.TRACE_BOTTOM) / (self.TRACE_TOP - self.TRACE_BOTTOM)
        dbd = self.get_scale() if db_per_div is None else db_per_div
        span_counts = self.TRACE_TOP - self.TRACE_BOTTOM
        return rl - (self.TRACE_TOP - raw) / span_counts * self.screen_range_db(dbd)

    def get_trace(self, trace: str = "A", take_sweep: bool = False,
                  binary: bool = True, linear: bool = False) -> np.ndarray:
        """Read a trace converted to levels in the current display unit (e.g. dBm).

        Set ``take_sweep=True`` to wait for a complete fresh sweep before reading.
        Set ``linear=True`` if the vertical scale is linear (``LL1``).
        """
        if take_sweep:
            self.take_sweep()
        ref = self.get_ref_level()
        dbd = None if linear else self.get_scale()
        raw = self.get_trace_raw(trace, binary=binary)
        return self.raw_to_level(raw, ref_level=ref, db_per_div=dbd, linear=linear)

    def get_frequency_axis(self, points: Optional[int] = None) -> np.ndarray:
        """Frequency (Hz) of each trace point from start to stop.

        In zero span the axis is time in seconds (0 .. sweep time).
        """
        n = points or self.get_trace_points()
        span = self.get_span()
        if span == 0:
            return np.linspace(0.0, self.get_sweep_time(), n)
        return np.linspace(self.get_start_freq(), self.get_stop_freq(), n)

    def get_trace_xy(self, trace: str = "A", take_sweep: bool = False,
                     binary: bool = True, linear: bool = False) -> Tuple[np.ndarray, np.ndarray]:
        """Return ``(frequencies_Hz, levels)`` for a trace."""
        levels = self.get_trace(trace, take_sweep=take_sweep, binary=binary, linear=linear)
        return self.get_frequency_axis(len(levels)), levels

    def set_trace_raw(self, data: Sequence[int], trace: str = "A") -> None:
        """Write raw trace data (ASCII, ``TAA``/``TAB``) into trace memory.

        The trace is blanked during the transfer and set to VIEW afterwards.
        ``len(data)`` must equal the current number of trace points.
        """
        t = self._trace_letter(trace)
        n = self.get_trace_points()
        if len(data) != n:
            raise R3261Error(f"data must have {n} points")
        self.write(f"{t}B")
        self.write(f"TA{t}")
        for v in data:
            self.write(str(int(v)))
        self.write(f"{t}V")

    # =============================================================================
    # Marker
    # =============================================================================
    def set_marker(self, hz: float) -> None:
        """Turn the normal marker on at the given frequency (``MK``).

        In zero span the value is a time in seconds; use :meth:`write`
        with an ``SC``/``MS``/``US`` unit in that case.
        """
        self.write(f"MK {self._freq(hz)}")

    def set_delta_marker(self, hz: float) -> None:
        """Delta marker on, positioned at the given frequency (``MKD``)."""
        self.write(f"MKD {self._freq(hz)}")

    def marker_off(self) -> None:
        self.write("MKOFF")

    def get_marker_mode(self) -> str:
        """``OFF``, ``NORMAL`` or ``DELTA`` (``MN?``)."""
        return {0: "OFF", 1: "NORMAL", 2: "DELTA"}.get(self.query_int("MN?"), "?")

    def get_marker_freq(self) -> float:
        """Marker frequency in Hz (difference if delta marker is active) (``MF?``)."""
        return self.query_float("MF?")

    def get_marker_level(self) -> float:
        """Marker level in display unit (difference in dB in delta mode) (``ML?``)."""
        return self.query_float("ML?")

    def get_marker(self) -> Tuple[float, float]:
        """``(frequency_Hz, level)`` of the active marker (``MFL?``)."""
        vals = self.query_floats("MFL?")
        if len(vals) < 2:
            raise R3261Error(f"Unexpected MFL? response: {vals}")
        return vals[0], vals[1]

    def peak_search(self) -> None:
        """Move the marker to the highest peak (``PS``)."""
        self.write("PS")

    def next_peak(self, direction: Optional[str] = None) -> None:
        """Next peak (``NXP``); ``direction='left'``/``'right'`` uses ``NXL``/``NXR``."""
        cmd = {None: "NXP", "left": "NXL", "right": "NXR"}.get(direction)
        if cmd is None:
            raise R3261Error("direction must be None, 'left' or 'right'")
        self.write(cmd)

    def min_search(self) -> None:
        """Move the marker to the minimum (``MIS``)."""
        self.write("MIS")

    def set_marker_trace(self, trace: str = "A") -> None:
        """Select the trace the marker is placed on (``MKTRACE TRA/TRB``)."""
        self.write(f"MKTRACE TR{self._trace_letter(trace)}")

    def set_continuous_peak(self, on: bool) -> None:
        """Continuous peak search after every sweep (``CP``)."""
        self.write(f"CP {self._onoff(on)}")

    def set_signal_track(self, on: bool) -> None:
        """Signal track: keeps the marker signal at the center (``SG``)."""
        self.write(f"SG {self._onoff(on)}")

    def marker_to_center(self) -> None:
        """Marker -> center frequency (``MKCF``)."""
        self.write("MKCF")

    def marker_to_ref_level(self) -> None:
        """Marker -> reference level (``MKRL``)."""
        self.write("MKRL")

    def peak_to_center(self) -> None:
        """Peak search, then peak -> center frequency (``PKCF``)."""
        self.write("PKCF")

    def peak_to_ref_level(self) -> None:
        """Peak search, then peak -> reference level (``PKRL``)."""
        self.write("PKRL")

    def delta_to_span(self) -> None:
        """Delta-marker frequency -> span (``MTSP``)."""
        self.write("MTSP")

    def marker_to_cf_step(self) -> None:
        """Marker frequency -> CF step size (``MKCS``)."""
        self.write("MKCS")

    def get_peak_list(self) -> List[Tuple[float, float]]:
        """List of detected peaks as ``(freq, level)`` (``PLS FREQ`` + ``PKLST?``).

        Response format per manual: ``n<DLM>f1,l1<DLM>f2,l2...``.
        """
        self.write("PLS FREQ")
        n = self.query_int("PKLST?")
        peaks = []
        for _ in range(n):
            vals = [float(x) for x in self.inst.read().strip().split(",")]
            peaks.append((vals[0], vals[1]))
        return peaks

    # =============================================================================
    # Frequency counter
    # =============================================================================
    def set_counter(self, on: bool, resolution_hz: Optional[float] = None) -> None:
        """Marker frequency counter on/off; resolution 1000, 100, 10 or 1 Hz (``COUNT``, ``CNn``)."""
        if resolution_hz is not None:
            code = self._COUNTER_RES.get(float(resolution_hz))
            if code is None:
                raise R3261Error("resolution_hz must be 1000, 100, 10 or 1")
            self.write(code)
        self.write(f"COUNT {self._onoff(on)}")

    def get_counter_freq(self) -> float:
        """Counted marker frequency in Hz (``CNRES?``)."""
        return self.query_float("CNRES?")

    # =============================================================================
    # Power measurements
    # =============================================================================
    def measure_channel_power(self, center_hz: Optional[float] = None,
                              width_hz: Optional[float] = None) -> float:
        """Channel power inside the measurement window (``PWCH`` / ``PWCH?``).

        ``center_hz`` / ``width_hz`` set the window (``WLX`` / ``WDX``).
        A sweep should be completed before reading (see :meth:`take_sweep`).
        """
        if center_hz is not None:
            self.write(f"WLX {self._freq(center_hz)}")
        if width_hz is not None:
            self.write(f"WDX {self._freq(width_hz)}")
        self.write("PWCH")
        return self.query_float("PWCH?")

    def measure_total_power(self) -> float:
        """Total power across the span (``PWTOTAL`` / ``PWTOTAL?``)."""
        self.write("PWTOTAL")
        return self.query_float("PWTOTAL?")

    def measure_obw(self, percent: Optional[float] = None) -> Tuple[float, float]:
        """Occupied bandwidth; returns ``(center_Hz, obw_Hz)`` (``OBW`` / ``OBW?``)."""
        if percent is not None:
            self.write(f"OBWPER {self._num(percent)}")
        self.write("OBW ON")
        vals = self.query_floats("OBW?")
        if len(vals) < 2:
            raise R3261Error(f"Unexpected OBW? response: {vals}")
        return vals[0], vals[1]

    def power_measurement_off(self) -> None:
        self.write("PWM")

    # =============================================================================
    # Convenience
    # =============================================================================
    def configure(self, center_hz: Optional[float] = None, span_hz: Optional[float] = None,
                  rbw_hz: Optional[float] = None, vbw_hz: Optional[float] = None,
                  ref_level: Optional[float] = None, attenuation_db: Optional[float] = None,
                  sweep_time_s: Optional[float] = None) -> None:
        """Set several common parameters in one call (``None`` = leave unchanged)."""
        if center_hz is not None:
            self.set_center_freq(center_hz)
        if span_hz is not None:
            self.set_span(span_hz)
        if rbw_hz is not None:
            self.set_rbw(rbw_hz)
        if vbw_hz is not None:
            self.set_vbw(vbw_hz)
        if ref_level is not None:
            self.set_ref_level(ref_level)
        if attenuation_db is not None:
            self.set_attenuation(attenuation_db)
        if sweep_time_s is not None:
            self.set_sweep_time(sweep_time_s)

    def get_settings(self) -> Dict[str, Union[float, str, bool]]:
        """Snapshot of the main settings."""
        return {
            "center_freq": self.get_center_freq(),
            "span": self.get_span(),
            "start_freq": self.get_start_freq(),
            "stop_freq": self.get_stop_freq(),
            "rbw": self.get_rbw(),
            "rbw_auto": self.get_rbw_auto(),
            "vbw": self.get_vbw(),
            "vbw_auto": self.get_vbw_auto(),
            "ref_level": self.get_ref_level(),
            "attenuation": self.get_attenuation(),
            "attenuation_auto": self.get_attenuation_auto(),
            "scale_db_per_div": self.get_scale(),
            "sweep_time": self.get_sweep_time(),
            "sweep_time_auto": self.get_sweep_time_auto(),
        }


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Quick connection test for the Advantest R3261")
    parser.add_argument("resource", nargs="?", default="/dev/ttyUSB0",
                        help="Prologix serial port (default /dev/ttyUSB0) or a VISA resource string")
    parser.add_argument("--address", type=int, default=8, help="GPIB address (default 8)")
    parser.add_argument("--backend", default="", help="pyvisa backend, e.g. @py")
    args = parser.parse_args()

    with R3261(args.resource, address=args.address, visa_library=args.backend) as sa:
        print("IDN:      ", sa.idn())
        for key, value in sa.get_settings().items():
            print(f"{key:18s} {value}")
