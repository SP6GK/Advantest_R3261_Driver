"""
Minimal transport for a Prologix GPIB-USB controller (FTDI serial, /dev/ttyUSBx).

The Prologix adapter is not a VISA device: it is a USB-serial port that accepts
``++`` configuration commands and forwards everything else to the GPIB bus.
This class exposes the small subset of the pyvisa resource API that the
R3261 driver uses (``write``, ``read``, ``query``, ``read_bytes``, ``clear``,
``close``, ``timeout``), so it can be passed to :class:`advantest_R3261.R3261`.

Only needs ``pyserial`` (``pip install pyserial``). The user must have access to
the serial port (on Linux: member of the ``dialout`` group).
"""

from __future__ import annotations

import time

import serial

__all__ = ["PrologixGPIB"]


class PrologixGPIB:
    """One GPIB device behind a Prologix GPIB-USB controller.

    Parameters
    ----------
    port:
        Serial port, e.g. ``/dev/ttyUSB0`` or
        ``/dev/serial/by-id/usb-Prologix_Prologix_GPIB-USB_Controller_...``.
    address:
        GPIB primary address of the instrument.
    timeout_ms:
        Overall read timeout (also settable later via the ``timeout`` attribute).
    """

    _ESCAPE = {27, ord("+"), ord("\r"), ord("\n")}

    def __init__(self, port: str, address: int = 8, timeout_ms: int = 10000):
        self.port = port
        self.address = int(address)
        self.timeout = timeout_ms  # ms, pyvisa-compatible attribute
        # attributes pyvisa users might set; kept for compatibility, not used
        self.read_termination = "\n"
        self.write_termination = "\n"
        self.resource_name = f"PROLOGIX::{port}::{self.address}"

        # Baud rate is irrelevant for the USB version but must be valid.
        self._ser = serial.Serial(port, 115200, timeout=0.1)
        time.sleep(0.1)
        self._ser.reset_input_buffer()
        for cmd in (
            "++savecfg 0",          # don't wear the EEPROM with our settings
            "++mode 1",             # controller mode
            f"++addr {self.address}",
            "++auto 0",             # only read when we ask (++read)
            "++eoi 1",              # assert EOI with the last byte we send
            "++eos 2",              # append LF to GPIB writes
            "++eot_enable 0",
            "++read_tmo_ms 1000",   # inter-character timeout on the GPIB side
        ):
            self._cmd(cmd)

    # -- helpers ---------------------------------------------------------------
    def _cmd(self, text: str) -> None:
        """Send a ``++`` command to the adapter itself."""
        self._ser.write((text + "\n").encode("ascii"))

    def _escape(self, data: bytes) -> bytes:
        out = bytearray()
        for b in data:
            if b in self._ESCAPE:
                out.append(27)
            out.append(b)
        return bytes(out)

    def adapter_query(self, text: str) -> str:
        """Query the adapter (e.g. ``++ver``) and return its reply."""
        self._ser.reset_input_buffer()
        self._cmd(text)
        return self._ser.readline().decode("ascii", "replace").strip()

    # -- pyvisa-like API -------------------------------------------------------
    def write(self, cmd: str) -> None:
        self._ser.reset_input_buffer()  # drop any leftover bytes of a previous reply
        self._ser.write(self._escape(cmd.encode("ascii")) + b"\n")

    def _readline(self, timeout_s: float) -> bytes:
        end = time.monotonic() + timeout_s
        buf = b""
        while time.monotonic() < end:
            buf += self._ser.read(self._ser.in_waiting or 1)
            if buf.endswith(b"\n"):
                break
        return buf

    def wait_ready(self, timeout_s: float = None) -> int:
        """Block until the instrument answers a serial poll; returns the status byte.

        The R3261 does not answer a serial poll while it is still processing
        earlier commands (e.g. a span change takes ~0.5 s). Reading before that
        returns its *previous* reply, so every read is preceded by this sync.
        """
        timeout_s = self.timeout / 1000.0 if timeout_s is None else timeout_s
        deadline = time.monotonic() + timeout_s
        while True:
            self._ser.reset_input_buffer()
            self._cmd("++spoll")
            line = self._readline(1.5).strip()
            if line.isdigit():
                return int(line)
            if time.monotonic() > deadline:
                raise TimeoutError(f"GPIB address {self.address} did not answer serial "
                                   f"poll within {timeout_s} s")

    def _read_until(self, done) -> bytes:
        """Sync, then issue ``++read eoi`` (repeatedly if needed) until ``done(buf)``."""
        self.wait_ready()
        self._ser.reset_input_buffer()
        deadline = time.monotonic() + self.timeout / 1000.0
        buf = b""
        while True:
            self._cmd("++read eoi")
            # adapter gives up after read_tmo_ms (1 s) without data from the instrument
            idle_until = time.monotonic() + 1.3
            while time.monotonic() < idle_until:
                chunk = self._ser.read(self._ser.in_waiting or 1)
                if chunk:
                    buf += chunk
                    idle_until = time.monotonic() + 1.3
                    if done(buf):
                        return buf
            if buf and not done(buf):
                # got a partial reply ending in EOI -> treat as complete
                return buf
            if time.monotonic() > deadline:
                raise TimeoutError(f"No reply from GPIB address {self.address} within "
                                   f"{self.timeout} ms")

    def read(self) -> str:
        """Read one response (up to LF / EOI) as text."""
        raw = self._read_until(lambda b: b.endswith(b"\n"))
        return raw.decode("ascii", "replace")

    def read_raw(self) -> bytes:
        return self._read_until(lambda b: b.endswith(b"\n"))

    def read_bytes(self, count: int, break_on_termchar: bool = False) -> bytes:
        """Read exactly ``count`` bytes (binary block); trailing delimiter is discarded."""
        raw = self._read_until(lambda b: len(b) >= count)
        if len(raw) < count:
            raise TimeoutError(f"Expected {count} bytes, got {len(raw)}")
        return raw[:count]

    def query(self, cmd: str) -> str:
        self.write(cmd)
        return self.read()

    def clear(self) -> None:
        """GPIB Selected Device Clear."""
        self._cmd("++clr")
        time.sleep(0.1)
        self._ser.reset_input_buffer()

    def local(self) -> None:
        """Return the instrument to front-panel (local) control."""
        self._cmd("++loc")

    def serial_poll(self) -> int:
        """GPIB serial poll; returns the status byte."""
        return self.wait_ready()

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()
