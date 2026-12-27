"""Offline tests for advantest_R3261 using a fake VISA resource (no hardware needed).

Run with:  python -m pytest -q   (or simply: python test_advantest_R3261.py)
"""

import struct

import numpy as np

from advantest_R3261 import R3261, R3261Error


class FakeInstrument:
    """Minimal stand-in for a pyvisa resource: records writes, answers queries."""

    def __init__(self, responses=None):
        self.timeout = 2000
        self.read_termination = None
        self.write_termination = None
        self.writes = []
        self.responses = dict(responses or {})
        self.read_queue = []
        self.binary = b""

    def clear(self):
        pass

    def close(self):
        pass

    def write(self, cmd):
        self.writes.append(cmd)

    def query(self, cmd):
        self.writes.append(cmd)
        return self.responses[cmd] + "\r\n"

    def read(self):
        return self.read_queue.pop(0)

    def read_bytes(self, count, break_on_termchar=False):
        return self.binary[:count]


def make(responses=None):
    fake = FakeInstrument(responses)
    return R3261(fake), fake


def test_init_sends_nothing():
    _, fake = make()
    assert fake.writes == []


def test_r3261_header_parsing():
    # Replies captured from a real R3261 over the Prologix adapter
    sa, _ = make({"CF?": "CF  0000001.3000E+9", "SP?": "SP  000000002600E+6",
                  "RL?": "REB  000000.0E+0", "SW?": "SW  0050E-3", "AT?": "AT  000010.0E+0",
                  "FO?": "0,FO  000000000000E+0", "BA?": "1", "RB?": "RB  000000000001E+6"})
    assert sa.get_center_freq() == 1.3e9
    assert sa.get_span() == 2.6e9
    assert sa.get_ref_level() == 0.0
    assert sa.get_sweep_time() == 0.05
    assert sa.get_attenuation() == 10.0
    assert sa.get_freq_offset() == 0.0
    assert sa.get_rbw_auto() is True
    assert sa.get_rbw() == 1e6
    assert R3261._parse_number("REB -00010.5E+0") == -10.5


def test_idn_fallback_when_unsupported():
    sa, fake = make({"CF?": "CF  0000001.3000E+9"})
    fake.responses["*IDN?"] = fake.responses["CF?"]  # R3261 re-sends the previous reply
    assert sa.idn().startswith("ADVANTEST,R3261,")


def test_frequency_commands():
    sa, fake = make({"CF?": "+1.000000000000E+08", "SP?": "+1.000000000000E+06"})
    sa.set_center_freq(100e6)
    sa.set_span(1.5e6)
    sa.set_start_freq(9e3)
    sa.set_stop_freq(3e9)
    assert fake.writes == ["CF 100000000HZ", "SP 1500000HZ", "FA 9000HZ", "FB 3000000000HZ"]
    assert sa.get_center_freq() == 100e6
    assert sa.get_span() == 1e6


def test_level_bw_sweep_commands():
    sa, fake = make({"DD?": "1", "AUNITS?": "2", "RB?": "+3.000000000000E+04"})
    sa.set_ref_level(-20.5)
    sa.set_attenuation(None)
    sa.set_attenuation(10)
    sa.set_scale(5)
    sa.set_rbw(30e3)
    sa.set_vbw(None)
    sa.set_sweep_time(0.05)
    sa.set_level_unit("dBuV")
    assert fake.writes == ["RL -20.5DB", "AA", "AT 10DB", "DD 5DB", "RB 30000HZ",
                               "VA", "SW 0.05SC", "AUNITS DBUV"]
    assert sa.get_scale() == 5.0
    assert sa.get_level_unit() == "dBuV"
    assert sa.get_rbw() == 30e3


def test_identity():
    sa, _ = make({"*IDN?": "ADVANTEST,R3261,123456789,A00", "CF?": "CF  0000001.3000E+9"})
    assert sa.get_identity() == {"manufacturer": "ADVANTEST", "model": "R3261",
                                 "serial": "123456789", "revision": "A00"}


def test_marker():
    sa, fake = make({"MFL?": "+2.000000000000E+05, +1.023437500000E+00", "ML?": "-8.818750000000E+01"})
    sa.peak_search()
    assert fake.writes[-1] == "PS"
    assert sa.get_marker() == (2e5, 1.0234375)
    assert sa.get_marker_level() == -88.1875


def test_binary_trace_and_scaling():
    raw = np.array([0, 400, 350, 233], dtype=">u2")
    sa, fake = make()
    fake.binary = raw.tobytes()
    data = sa.get_trace_raw("A", binary=True, points=4)
    assert list(data) == [0, 400, 350, 233]
    assert fake.writes[-1] == "TBA?"
    # 10 dB/div covers 80 dB on the R3261 (measured)
    levels = sa.raw_to_level(data, ref_level=0.0, db_per_div=10)
    np.testing.assert_allclose(levels, [-80.0, 0.0, -10.0, -33.4])
    # other scales cover 10 divisions
    np.testing.assert_allclose(sa.raw_to_level([0, 200, 400], ref_level=-20, db_per_div=5),
                               [-70.0, -45.0, -20.0])


def test_binary_is_big_endian():
    sa, fake = make()
    fake.binary = struct.pack(">2H", 0x1234, 233)
    assert list(sa.get_trace_raw("B", points=2)) == [0x1234, 233]
    assert "TBB?" in fake.writes


def test_ascii_trace():
    sa, fake = make()
    fake.read_queue = [" 000", " 400", " 233"]
    assert list(sa.get_trace_raw("A", binary=False, points=3)) == [0, 400, 233]


def test_get_trace_xy():
    sa, fake = make({"RL?": "-1.000000000000E+01", "DD?": "0",
                     "SP?": "+1.000000000000E+06", "FA?": "+9.950000000000E+07",
                     "FB?": "+1.005000000000E+08"})
    fake.binary = np.full(701, 400, dtype=">u2").tobytes()
    f, lv = sa.get_trace_xy("A")
    assert len(f) == len(lv) == 701
    assert f[0] == 99.5e6 and f[-1] == 100.5e6
    assert np.all(lv == -10.0)


def test_trace_modes_and_detector():
    sa, fake = make({"TA?": "13", "DET?": "1"})
    sa.set_trace_mode("maxhold")
    sa.set_trace_mode("write", "B")
    sa.set_detector("sample", "B")
    assert fake.writes == ["AMAX ON", "BW", "DETB SMP"]
    assert sa.get_trace_mode("A") == "MAXHOLD"
    assert sa.get_detector() == "POSITIVE"


def test_invalid_args():
    sa, _ = make()
    for call in (lambda: sa.set_scale(3), lambda: sa.set_scale(7),
                 lambda: sa.set_detector("rms"), lambda: sa.get_trace_raw("C")):
        try:
            call()
        except R3261Error:
            pass
        else:
            raise AssertionError("expected R3261Error")


if __name__ == "__main__":
    import sys
    failures = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as exc:  # noqa: BLE001
                failures += 1
                print(f"FAIL {name}: {exc!r}")
    sys.exit(1 if failures else 0)
