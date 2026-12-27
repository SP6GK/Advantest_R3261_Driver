"""
Demo: read a spectrum from the Advantest R3261 and plot it with matplotlib.

Frequencies (x axis) and levels (y axis) are stored in numpy arrays
(``freqs_hz``, ``levels_dbm``); ``.tolist()`` gives plain Python lists.

Examples
--------
    python3 demo_plot_spectrum.py                          # 1 GHz, 20 MHz span, RL -20 dBm
    python3 demo_plot_spectrum.py --center 100e6 --span 50e6 --ref -10
    python3 demo_plot_spectrum.py --keep                   # keep the analyzer's current settings
    python3 demo_plot_spectrum.py --live                   # update the plot continuously
    python3 demo_plot_spectrum.py --save spectrum.png --csv spectrum.csv --no-show
"""

import argparse
import time

import numpy as np
import matplotlib.pyplot as plt

from advantest_R3261 import R3261


def read_spectrum(sa: R3261):
    """Return (freqs_hz, levels_dbm, info) for trace A, from a complete fresh sweep."""
    sa.take_sweep()                       # make sure the trace belongs to the current settings
    info = {
        "start": sa.get_start_freq(),
        "stop": sa.get_stop_freq(),
        "ref_level": sa.get_ref_level(),
        "db_per_div": sa.get_scale(),
        "rbw": sa.get_rbw(),
        "vbw": sa.get_vbw(),
        "sweep_time": sa.get_sweep_time(),
        "attenuation": sa.get_attenuation(),
    }
    raw = sa.get_trace_raw("A")                                   # 701 integers, 0..400
    levels_dbm = sa.raw_to_level(raw, ref_level=info["ref_level"],
                                 db_per_div=info["db_per_div"])   # numpy array, dBm
    freqs_hz = np.linspace(info["start"], info["stop"], len(levels_dbm))  # numpy array, Hz
    return freqs_hz, levels_dbm, info


def fmt_hz(hz: float) -> str:
    for unit, scale in (("GHz", 1e9), ("MHz", 1e6), ("kHz", 1e3)):
        if abs(hz) >= scale:
            return f"{hz / scale:g} {unit}"
    return f"{hz:g} Hz"


def draw(ax, freqs_hz, levels_dbm, info):
    ax.clear()
    x_mhz = freqs_hz / 1e6
    ax.plot(x_mhz, levels_dbm, lw=1.0, color="tab:blue", label="Trace A")

    # Peak (computed from the arrays, not from the analyzer's marker)
    i = int(np.argmax(levels_dbm))
    ax.plot(x_mhz[i], levels_dbm[i], "v", color="tab:red", ms=8)
    ax.annotate(f"{x_mhz[i]:.4f} MHz\n{levels_dbm[i]:.1f} dBm", (x_mhz[i], levels_dbm[i]),
                textcoords="offset points", xytext=(10, -5), color="tab:red", va="top")

    # Same vertical window as the analyzer screen
    top = info["ref_level"]
    bottom = top - R3261.screen_range_db(info["db_per_div"])
    ax.set_ylim(bottom, top)
    ax.set_yticks(np.arange(bottom, top + 0.1, info["db_per_div"]))
    ax.set_xlim(x_mhz[0], x_mhz[-1])
    ax.set_xticks(np.linspace(x_mhz[0], x_mhz[-1], 11))
    ax.grid(True, alpha=0.4)
    ax.set_xlabel("Frequency [MHz]")
    ax.set_ylabel("Level [dBm]")
    ax.set_title(
        f"Advantest R3261   CF {fmt_hz((info['start'] + info['stop']) / 2)}   "
        f"Span {fmt_hz(info['stop'] - info['start'])}\n"
        f"RBW {fmt_hz(info['rbw'])}   VBW {fmt_hz(info['vbw'])}   "
        f"SWP {info['sweep_time'] * 1e3:g} ms   ATT {info['attenuation']:g} dB   "
        f"RL {info['ref_level']:g} dBm   {info['db_per_div']:g} dB/div",
        fontsize=10)


def main():
    p = argparse.ArgumentParser(description="Plot the R3261 spectrum with matplotlib")
    p.add_argument("--port", default="/dev/ttyUSB0", help="Prologix serial port")
    p.add_argument("--address", type=int, default=8, help="GPIB address of the analyzer")
    p.add_argument("--center", type=float, default=1e9, help="center frequency [Hz]")
    p.add_argument("--span", type=float, default=20e6, help="span [Hz]")
    p.add_argument("--ref", type=float, default=-20.0, help="reference level [dBm]")
    p.add_argument("--rbw", type=float, default=None, help="RBW [Hz] (default: auto)")
    p.add_argument("--keep", action="store_true", help="don't change analyzer settings")
    p.add_argument("--live", action="store_true", help="refresh the plot until the window is closed")
    p.add_argument("--save", help="save the plot to this image file")
    p.add_argument("--csv", help="save frequency/level data to this CSV file")
    p.add_argument("--no-show", action="store_true", help="don't open a plot window")
    args = p.parse_args()

    with R3261(args.port, address=args.address) as sa:
        print("Connected:", sa.idn())
        if not args.keep:
            sa.set_center_freq(args.center)
            sa.set_span(args.span)
            sa.set_ref_level(args.ref)
            sa.set_rbw(args.rbw)          # None -> AUTO

        freqs_hz, levels_dbm, info = read_spectrum(sa)
        i = int(np.argmax(levels_dbm))
        print(f"{len(freqs_hz)} points, {fmt_hz(freqs_hz[0])} .. {fmt_hz(freqs_hz[-1])}")
        print(f"Peak: {freqs_hz[i] / 1e6:.4f} MHz  {levels_dbm[i]:.2f} dBm")

        if args.csv:
            np.savetxt(args.csv, np.column_stack([freqs_hz, levels_dbm]), delimiter=",",
                       header="frequency_hz,level_dbm", comments="", fmt=["%.1f", "%.2f"])
            print("Data saved to", args.csv)

        fig, ax = plt.subplots(figsize=(10, 5.5))
        draw(ax, freqs_hz, levels_dbm, info)
        fig.tight_layout()
        if args.save:
            fig.savefig(args.save, dpi=120)
            print("Plot saved to", args.save)

        if args.live and not args.no_show:
            plt.ion()
            plt.show()
            while plt.fignum_exists(fig.number):
                freqs_hz, levels_dbm, info = read_spectrum(sa)
                draw(ax, freqs_hz, levels_dbm, info)
                fig.canvas.draw_idle()
                plt.pause(0.05)
        elif not args.no_show:
            plt.show()


if __name__ == "__main__":
    main()
