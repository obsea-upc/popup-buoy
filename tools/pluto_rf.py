"""Bench RF check of a buoy's satellite transmitter with an ADALM-PLUTO.

The buoy's antenna output goes by cable to the Pluto's RX through ~50-60 dB of attenuation
(first a 30 dB attenuator rated >= 2 W: the Arribada puts out 27 dBm and would destroy the Pluto
otherwise). The script listens around 401.65 MHz with a FIXED gain, so readings from different
buoys are comparable, and reports every burst it sees: power, frequency, length and how stable
power and frequency stay inside the burst (a sagging PA supply shows up as both drooping).

  python tools/pluto_rf.py info                       # find the Pluto, noise floor
  python tools/pluto_rf.py listen --seconds 120 --label B4 [--csv out.csv]

Needs libiio 0.26 (no installer: the Windows.zip of the v0.26 release, VS-2022-x64 folder) in
%LOCALAPPDATA%\\popup-buoy-pluto\\bin, and:
  uv run --no-project --python 3.12 --with pyadi-iio --with pylibiio==0.25 --with numpy python tools/pluto_rf.py ...
"""
import argparse, csv, os, sys, time
import numpy as np

BIN = os.path.join(os.environ.get("LOCALAPPDATA", ""), "popup-buoy-pluto", "bin")
if os.path.isdir(BIN):
    os.add_dll_directory(BIN); os.environ["PATH"] = BIN + os.pathsep + os.environ["PATH"]
import iio, adi

CENTER = 401_650_000          # middle of the Arribada's 401.62-401.68 MHz band
FS = 1_000_000                # 1 MS/s: +-500 kHz around the centre, plenty for a ~30 kHz Argos channel
FULL = 2048.0                 # 12-bit ADC: samples come as int16 in +-2048

def find_uri(uri):
    if uri: return uri
    # USB first: the Pluto's own network (192.168.2.x) clashes with the SARTI WiFi, which uses the same range.
    ctx = iio.scan_contexts()
    usb = [u for u, d in ctx.items() if u.startswith("usb:") and ("PlutoSDR" in d or "ADALM-PLUTO" in d)]
    if usb: return usb[0]
    for u, desc in ctx.items():
        if "PlutoSDR" in desc or "ADALM-PLUTO" in desc: return u
    return "ip:192.168.2.1"                      # Pluto's default USB-ethernet address

def open_pluto(uri, gain):
    sdr = adi.Pluto(uri=uri)
    sdr.rx_lo = CENTER; sdr.sample_rate = FS; sdr.rx_rf_bandwidth = 200_000
    sdr.gain_control_mode_chan0 = "manual"; sdr.rx_hardwaregain_chan0 = gain
    sdr.rx_buffer_size = 2 ** 18                 # ~0.26 s per read
    sdr.rx(); sdr.rx()                           # flush the stale buffers
    return sdr

def dbfs(x): return 10 * np.log10(np.mean(np.abs(x) ** 2) / FULL ** 2 + 1e-20)

def burst_stats(x):
    """Power, frequency, length and in-burst stability of one burst (complex samples)."""
    n = len(x); q = max(n // 10, 64)
    ph = np.unwrap(np.angle(x)); f_inst = np.diff(ph) * FS / (2 * np.pi)
    spec = np.abs(np.fft.fftshift(np.fft.fft(x * np.hanning(n)))) ; fr = np.fft.fftshift(np.fft.fftfreq(n, 1 / FS))
    return {"len_ms": round(1000 * n / FS, 1), "power_dbfs": round(dbfs(x), 2),
            "freq_hz": round(CENTER + fr[np.argmax(spec)]),
            "droop_db": round(dbfs(x[-q:]) - dbfs(x[:q]), 2),                 # end minus start
            "drift_hz": round(float(np.median(f_inst[-q:]) - np.median(f_inst[:q]))),
            "bw_99_khz": round(occupied_bw(spec, fr) / 1000, 1)}

def occupied_bw(spec, fr):
    p = spec ** 2; c = np.cumsum(p) / p.sum()
    return fr[np.searchsorted(c, 0.995)] - fr[np.searchsorted(c, 0.005)]

def save(path, rows):                         # one line per burst, written as it happens
    if not path: return
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["date", "label", "t", "power_dbfs", "freq_hz", "len_ms", "droop_db", "drift_hz", "bw_99_khz"])
        if new: w.writeheader()
        for r in rows: w.writerow({"date": time.strftime("%Y-%m-%d"), **r})

def cmd_info(a):
    uri = find_uri(a.uri); print("contexts:", iio.scan_contexts() or "none", "| using", uri)
    sdr = open_pluto(uri, a.gain)
    x = sdr.rx(); print(f"LO {sdr.rx_lo / 1e6:.3f} MHz, fs {sdr.sample_rate / 1e6:.2f} MS/s, gain {a.gain} dB")
    print(f"noise floor {dbfs(x):.1f} dBFS (with the cable and attenuators connected, nothing transmitting)")

def cmd_listen(a):
    uri = find_uri(a.uri); sdr = open_pluto(uri, a.gain)
    noise = np.median([dbfs(sdr.rx()) for _ in range(4)]); thr = noise + a.snr
    print(f"{uri}: noise {noise:.1f} dBFS, burst threshold {thr:.1f} dBFS, listening {a.seconds} s ...", flush=True)
    win = 1000                                     # 1 ms power windows
    bursts, cur, t_end = [], None, time.time() + a.seconds
    while time.time() < t_end:
        x = sdr.rx(); t0 = time.time() - len(x) / FS
        m = len(x) // win; pw = 10 * np.log10(np.mean(np.abs(x[:m * win].reshape(m, win)) ** 2, axis=1) / FULL ** 2 + 1e-20)
        on = pw > thr
        for k in range(m):
            seg = x[k * win:(k + 1) * win]
            if on[k]:
                if cur is None: cur = {"t": t0 + k * win / FS, "chunks": []}
                cur["chunks"].append(seg)
            elif cur is not None:
                b = np.concatenate(cur["chunks"])
                if len(b) >= 20 * win:               # ignore glitches under 20 ms
                    s = burst_stats(b); s["t"] = time.strftime("%H:%M:%S", time.localtime(cur["t"])); s["label"] = a.label
                    bursts.append(s); save(a.csv, [s]); print(f"  burst {len(bursts)} {s['t']}: {s['power_dbfs']} dBFS, {s['freq_hz'] / 1e6:.4f} MHz, "
                                            f"{s['len_ms']} ms, droop {s['droop_db']} dB, drift {s['drift_hz']} Hz, bw {s['bw_99_khz']} kHz", flush=True)
                cur = None
    if bursts:
        P = [b["power_dbfs"] for b in bursts]
        print(f"{a.label}: {len(bursts)} bursts, power {np.median(P):.1f} dBFS (spread {max(P) - min(P):.1f} dB), "
              f"freq {np.median([b['freq_hz'] for b in bursts]) / 1e6:.4f} MHz")
    else: print(f"{a.label}: NO BURST in {a.seconds} s")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("info", "listen"):
        p = sub.add_parser(name); p.add_argument("--uri"); p.add_argument("--gain", type=int, default=0)   # 10 dB compresses ~0.6 dB with 40 dB of attenuation (15 Oct)
        if name == "listen":
            p.add_argument("--seconds", type=int, default=120); p.add_argument("--label", default="buoy")
            p.add_argument("--snr", type=float, default=10.0); p.add_argument("--csv")
    a = ap.parse_args(); {"info": cmd_info, "listen": cmd_listen}[a.cmd](a)
