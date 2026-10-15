"""validate_buoy: RF check of a CLOSED buoy, with its antenna, in the validation fixture next to the Pluto.

prepare_buoy leaves the buoy in state VAL (7): on the lab WiFi it keeps asking this PC what to do
(val_mode.cpp). This script answers it, fires the bursts, listens with the Pluto at the same time and
matches every burst the buoy reports (when it went out and whether the module accepted it) against what
the Pluto heard. Then it tells the buoy where to go next.

  python tools/validate_buoy.py --buoy 4                      # 10 bursts every 5 s, verdict, GO if OK
  python tools/validate_buoy.py --buoy 4 --keep               # verdict, buoy stays in VAL waiting
  python tools/validate_buoy.py --buoy 4 --only-go            # no test, just release it to its next state
  python tools/validate_buoy.py --buoy 4 --state 4 --sleep 600   # GO forcing DM in 600 s (0..6: CONFIG..FRM)

Run with:  uv run --no-project --python 3.12 --with pyadi-iio --with pylibiio==0.25 --with numpy python tools/validate_buoy.py ...
Chain: fixture antenna -> 2 x 20 dB -> Pluto RX (never without the attenuators). Results appended to
hardware/tests/rf_bench/validate.csv (one line per run) and validate_bursts.csv (one per burst).
"""
import argparse, csv, json, os, sys, threading, time, statistics as S
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pluto_rf as P

OUT = os.path.normpath(os.path.join(HERE, "..", "hardware", "tests", "rf_bench"))
REF_FILE = os.path.join(OUT, "validate_ref.json")       # {"<setup>": {"power_dbfs": ..}}, set with --set-ref
BAND = (401_620_000, 401_680_000)
STATES = {0: "CONFIG", 1: "DEPLOY", 2: "SEABED", 4: "DM", 5: "LOWPWR", 6: "FRM"}

def now(): return time.time()
def say(m): print(time.strftime("%H:%M:%S ") + m, flush=True)

# ---------------------------------------------------------------- buoy side (HTTP)
class Session:
    def __init__(self, buoy):
        self.buoy = buoy; self.lock = threading.Lock()
        self.command = "WAIT"; self.polls = []; self.bursts = []; self.bye = None; self.offsets = []

class Handler(BaseHTTPRequestHandler):
    session = None
    def log_message(self, *a): pass
    def reply(self, text):
        b = text.encode(); self.send_response(200); self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        u = urlparse(self.path); q = {k: v[0] for k, v in parse_qs(u.query).items()}; s = self.session
        if q.get("id") != str(s.buoy): return self.reply("WAIT")      # another buoy in VAL: ignore it
        with s.lock:
            if u.path == "/val/poll":
                q["pc"] = now(); s.polls.append(q)
                if "t" in q: s.offsets.append(q["pc"] - int(q["t"]))
                cmd = s.command
                if cmd.startswith("TX"): s.command = "WAIT"            # one series per order
                return self.reply(cmd)
            if u.path == "/val/burst":
                q["pc"] = now(); s.bursts.append(q); return self.reply("OK")
            if u.path == "/val/bye":
                s.bye = q; return self.reply("OK")
        self.reply("WAIT")

# ---------------------------------------------------------------- Pluto side
class Listener(threading.Thread):
    def __init__(self, uri, gain):
        super().__init__(daemon=True); self.uri, self.gain = uri, gain
        self.bursts = []; self.stop = False; self.ready = threading.Event(); self.noise = None; self.err = None
    def run(self):
        try:
            sdr = P.open_pluto(P.find_uri(self.uri), self.gain)
            self.noise = float(np.median([P.dbfs(sdr.rx()) for _ in range(4)])); thr = self.noise + 10
            self.ready.set(); win = 1000; cur = None
            while not self.stop:
                x = sdr.rx(); t0 = now() - len(x) / P.FS; m = len(x) // win
                pw = 10 * np.log10(np.mean(np.abs(x[:m * win].reshape(m, win)) ** 2, axis=1) / P.FULL ** 2 + 1e-20)
                for k in range(m):
                    if pw[k] > thr:
                        if cur is None: cur = {"t": t0 + k * win / P.FS, "chunks": []}
                        cur["chunks"].append(x[k * win:(k + 1) * win])
                    elif cur is not None:
                        b = np.concatenate(cur["chunks"])
                        if len(b) >= 20 * win:
                            st = P.burst_stats(b); st["t"] = cur["t"]; self.bursts.append(st)
                        cur = None
        except Exception as e:
            self.err = e; self.ready.set()

# ---------------------------------------------------------------- verdict
def evaluate(s, heard, ref, tol, n):
    off = min(s.offsets) if s.offsets else 0.0               # PC - buoy RTC; HTTP latency only adds, so the smallest is closest
    rows, used = [], set()
    for b in sorted(s.bursts, key=lambda b: int(b["k"])):
        t0 = int(b["t"]) + off; t1 = t0 + int(b["dur"]) / 1000 + 2.0
        cand = [(i, h) for i, h in enumerate(heard) if i not in used and t0 - 3.0 <= h["t"] <= t1]   # offset carries the HTTP latency
        h = None
        if cand: i, h = cand[0]; used.add(i)
        rows.append({"k": int(b["k"]), "module_ok": b["ok"] == "1", "heard": h is not None,
                     "power_dbfs": h["power_dbfs"] if h else None, "freq_hz": h["freq_hz"] if h else None,
                     "len_ms": h["len_ms"] if h else None, "droop_db": h["droop_db"] if h else None,
                     "lag_s": round(h["t"] - t0, 2) if h else None})
    acc = [r for r in rows if r["module_ok"]]; got = [r for r in rows if r["heard"]]
    P_ = [r["power_dbfs"] for r in got]
    v = {"reported": len(rows), "expected": n, "accepted": len(acc), "heard": len(got),
         "power_med": round(S.median(P_), 2) if P_ else None, "power_spread": round(max(P_) - min(P_), 2) if P_ else None,
         "len_med": S.median([r["len_ms"] for r in got]) if got else None,
         "droop_min": min(r["droop_db"] for r in got) if got else None,
         "freq": S.median([r["freq_hz"] for r in got]) if got else None, "clock_offset_s": round(off, 1)}
    fails = []
    if len(rows) < n: fails.append(f"la boya solo informo de {len(rows)} de {n} rafagas")
    if len(acc) < len(rows): fails.append(f"el modulo rechazo {len(rows) - len(acc)}")
    if len(got) < len(acc): fails.append(f"{len(acc) - len(got)} confirmadas por el modulo NO se oyeron")
    if P_ and ref is not None and v["power_med"] < ref - tol: fails.append(f"potencia {v['power_med']} dBFS, {ref - v['power_med']:.1f} dB por debajo de la referencia")
    if P_ and v["power_spread"] > 3: fails.append(f"potencia inestable entre rafagas ({v['power_spread']} dB)")
    if got and not 780 <= v["len_med"] <= 920: fails.append(f"rafagas de {v['len_med']} ms (esperado ~850)")
    if got and v["droop_min"] < -1.5: fails.append(f"caida dentro de la rafaga de hasta {v['droop_min']} dB")
    if got and not BAND[0] <= v["freq"] <= BAND[1]: fails.append(f"frecuencia {v['freq'] / 1e6:.4f} MHz fuera de la banda")
    v["ok"] = not fails; v["fails"] = fails
    return v, rows

def save(buoy, v, rows, info):
    os.makedirs(OUT, exist_ok=True); stamp = time.strftime("%Y-%m-%d %H:%M:%S")
    f1 = os.path.join(OUT, "validate.csv"); new = not os.path.exists(f1)
    with open(f1, "a", newline="") as f:
        w = csv.writer(f)
        if new: w.writerow(["fecha", "boya", "modulo", "id_modulo", "bateria", "resultado", "oidas", "confirmadas", "pedidas",
                            "potencia_dbfs", "dispersion_db", "duracion_ms", "caida_min_db", "freq_hz", "referencia", "montaje", "fallos"])
        w.writerow([stamp, buoy, info.get("mod"), info.get("sat"), info.get("bat"), "OK" if v["ok"] else "FALLA", v["heard"],
                    v["accepted"], v["expected"], v["power_med"], v["power_spread"], v["len_med"], v["droop_min"], v["freq"],
                    v.get("ref"), v.get("setup"), " | ".join(v["fails"])])
    f2 = os.path.join(OUT, "validate_bursts.csv"); new = not os.path.exists(f2)
    with open(f2, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["fecha", "boya"] + list(rows[0].keys()) if rows else ["fecha", "boya"])
        if new: w.writeheader()
        for r in rows: w.writerow({"fecha": stamp, "boya": buoy, **r})

# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--buoy", type=int, required=True)
    ap.add_argument("--port", type=int, default=8088)
    ap.add_argument("--n", type=int, default=10); ap.add_argument("--spacing", type=int, default=5)
    ap.add_argument("--keep", action="store_true", help="do not release the buoy after the test")
    ap.add_argument("--only-go", action="store_true", help="no test: just send GO")
    ap.add_argument("--state", type=int, default=-1, help="force the state after VAL (0,1,2,4,5,6)")
    ap.add_argument("--sleep", type=int, default=0, help="seconds of sleep before that state (0 = buoy default)")
    ap.add_argument("--set-ref", action="store_true", help="store this run's power as the reference of --setup")
    ap.add_argument("--setup", default="antena", choices=("antena", "cable"),
                    help="antena: fixture with both antennas (normal); cable: conducted bench, for diagnosis")
    ap.add_argument("--tol", type=float, default=3.0); ap.add_argument("--gain", type=int, default=0)
    ap.add_argument("--uri"); ap.add_argument("--wait", type=int, default=600, help="max seconds waiting for the buoy")
    ap.add_argument("--no-listen", action="store_true", help="only command the buoy (Pluto read by another process)")
    ap.add_argument("--confirm", action="store_true", help="hold the buoy in WAIT until Enter is pressed (or the file "
                    "hardware/tests/rf_bench/GO exists): time to close it and put it in the fixture")
    a = ap.parse_args()
    if a.state not in (-1, *STATES): sys.exit("--state: 0 CONFIG, 1 DEPLOY, 2 SEABED, 4 DM, 5 LOWPWR, 6 FRM")
    refs = json.load(open(REF_FILE)) if os.path.exists(REF_FILE) else {}
    ref = refs.get(a.setup, {}).get("power_dbfs")
    if ref is None: print(f"(sin referencia para el montaje '{a.setup}': la potencia no se juzga; usa --set-ref con una boya buena)")

    s = Session(a.buoy); Handler.session = s
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    say(f"servidor VAL en el puerto {a.port}; esperando a la boya {a.buoy} (hasta {a.wait} s)...")
    t0 = now()
    warned = False
    while not s.polls and now() - t0 < a.wait:
        time.sleep(0.2)
        if not warned and now() - t0 > 40:
            warned = True
            say("40 s sin noticias de la boya. Comprueba que este PC sigue en el wifi del laboratorio (a veces se desconecta solo) "
                "y que la boya tiene bateria y esta en VAL")
    if not s.polls: say("la boya no ha llamado: esta en VAL, con bateria y en el wifi? VAL_SERVER del conf.txt = IP de este PC?"); sys.exit(2)
    info = s.polls[-1]
    say(f"boya {a.buoy}: {info.get('mod')} {info.get('sat')}, bateria {info.get('bat')} V, wifi {info.get('rssi')} dBm, "
        f"despues de VAL -> {info.get('next')}, reloj {min(s.offsets):+.1f} s respecto al PC")

    # No bursts on USB power: there the module confirms bursts it does not radiate, and a bench session
    # right after prepare_buoy would otherwise fire before the buoy is closed and on its battery.
    if not a.only_go:
        warned_bat = False
        while True:
            try: bat = float(s.polls[-1].get("bat", 0))
            except ValueError: bat = 0.0
            if bat >= 3.3: break
            if not warned_bat:
                say(f"bateria {bat:.2f} V: la boya va por USB. Cierrala, ponla en el soporte y conecta la bateria; espero...")
                warned_bat = True
            if now() - t0 > a.wait: say("sin bateria en el tiempo de espera"); sys.exit(2)
            time.sleep(1)
        info = s.polls[-1]
        if warned_bat: say(f"bateria {info.get('bat')} V")
        if a.confirm:
            flag = os.path.join(OUT, "GO")
            if os.path.exists(flag): os.remove(flag)
            say("la boya espera. Cierrala y colocala en el soporte; luego pulsa Enter (o crea el fichero GO)")
            done = threading.Event()
            def enter():
                try: input(); done.set()
                except Exception: pass
            threading.Thread(target=enter, daemon=True).start()
            while not done.is_set() and not os.path.exists(flag): time.sleep(0.5)
            if os.path.exists(flag): os.remove(flag)
            info = s.polls[-1]
            say(f"confirmado: boya cerrada, bateria {info.get('bat')} V, wifi {info.get('rssi')} dBm. Empezamos")
    go = "GO" if a.state < 0 else f"GO {a.state} {a.sleep or 10}"
    if a.state < 0 and a.sleep: go = f"GO -1 {a.sleep}"
    if a.only_go:
        with s.lock: s.command = go
    else:
        if a.no_listen:
            L = Listener(a.uri, a.gain); L.noise = 0.0
        else:
            L = Listener(a.uri, a.gain); L.start(); L.ready.wait(15)
            if L.err or L.noise is None: say(f"Pluto: {L.err or 'no arranca'}"); sys.exit(3)
        say(f"Pluto escuchando (ruido {L.noise:.1f} dBFS). Orden: {a.n} rafagas cada {a.spacing} s")
        with s.lock: s.command = f"TX {a.n} {a.spacing}"
        tmax = now() + a.n * (a.spacing + 12) + 60   # reports arrive after the series (WiFi off meanwhile)
        last = 0
        while now() < tmax:
            with s.lock: nb = len(s.bursts)
            if nb != last:
                b = s.bursts[-1]; last = nb
                say(f"  rafaga {b['k']}/{b['n']}: modulo {'OK' if b['ok'] == '1' else 'RECHAZA'} en {b['dur']} ms; Pluto lleva {len(L.bursts)}")
            if nb >= a.n: time.sleep(4); break
            if nb and now() - s.bursts[-1]["pc"] > 30: say(f"  sin mas informes en 30 s ({nb} de {a.n})"); break
            time.sleep(0.3)
        L.stop = True; time.sleep(0.5)
        v, rows = evaluate(s, list(L.bursts), ref, a.tol, a.n); v["ref"] = ref
        for r in rows:
            say(f"  #{r['k']:2d} modulo {'OK ' if r['module_ok'] else 'NO '} " +
                (f"oida {r['power_dbfs']} dBFS {r['freq_hz'] / 1e6:.4f} MHz {r['len_ms']} ms caida {r['droop_db']} dB" if r["heard"] else "NO OIDA"))
        say(f"{'OK' if v['ok'] else 'FALLA'}: oidas {v['heard']}/{v['accepted']} confirmadas ({v['expected']} pedidas), "
            f"potencia {v['power_med']} dBFS (+-{v['power_spread']}), referencia {ref}")
        for f in v["fails"]: say("   - " + f)
        v["setup"] = a.setup; save(a.buoy, v, rows, info)
        if a.set_ref and v["heard"]:
            refs[a.setup] = {"power_dbfs": v["power_med"], "buoy": a.buoy, "date": time.strftime("%Y-%m-%d %H:%M")}
            json.dump(refs, open(REF_FILE, "w"), indent=1)
            say(f"referencia del montaje '{a.setup}' guardada: {v['power_med']} dBFS (boya {a.buoy})")
        if a.keep or not v["ok"]:
            say("la boya se queda en VAL esperando (otra prueba, o --only-go para soltarla; sola se va en 15 min)"); return
        with s.lock: s.command = go
    t1 = now()
    while s.bye is None and now() - t1 < 30: time.sleep(0.2)
    say(f"boya {a.buoy} -> {s.bye['state']} en {s.bye['sleep']} s" if s.bye else "la boya no confirmo el GO (lo hara al volver a preguntar)")

if __name__ == "__main__": main()
