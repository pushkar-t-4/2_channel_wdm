"""
Fast two-channel WDM BER sweep (PC side). Works with ber_logger_fast.ino on the Arduino.

For every bit rate it runs: red alone, green alone, both together, and saves
  rate_XXXXX_red_only.csv / _green_only.csv / _both.csv   one row per bit (unless --no-bit-csv)
  summary.csv        one row per run: errors, BER, Q, levels, noise, threshold, timing, VALID/INVALID
  wdm_summary.csv    one row per rate: alone vs both (Q penalty) and crosstalk both ways
  setup.txt          settings and the calibration at each rate

Setup (once):   pip install pyserial
Run:            python ber_sweep_fast.py COM4 --label wdm_fast
Examples:       python ber_sweep_fast.py COM4 --label quick --bits 20000 --rates 10000 40000 60000
                python ber_sweep_fast.py COM4 --label final60k --bits 1000000 --rates 60000

Fast ADC: --fast auto (default) uses normal ADC up to 30 kbit/s (better Q values) and fast ADC above.
In fast-ADC runs the readings are noisier, so Q reads lower than the real link; error counts stay valid.
Threshold: for each run, halfway between the average 1 and average 0 of that same run (per channel).
A run is INVALID if any bit started late (the Uno could not keep up); its numbers should not be used.
Close the Arduino Serial Monitor first.
"""
import argparse, csv, datetime, math, os, sys, time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing. Install it with:  pip install pyserial")

NAMES = ["red", "green"]
MODE_NAMES = {1: "red_only", 2: "green_only", 3: "both"}


def xt_db(sig, leak, floor):
    if sig < 10:
        return "n/a"
    if leak < floor:
        return f"< {10 * math.log10(floor / sig):.1f}"
    return f"{10 * math.log10(leak / sig):.1f}"


def stats(values):
    n = len(values)
    if n == 0:
        return 0.0, 0.0, 0, None, None
    m = sum(values) / n
    var = sum((v - m) ** 2 for v in values) / n
    return m, math.sqrt(var), n, min(values), max(values)


def main():
    ap = argparse.ArgumentParser(description="Fast two-channel WDM BER sweep")
    ap.add_argument("port", help="Arduino port, e.g. COM4")
    ap.add_argument("--label", default="wdm_fast")
    ap.add_argument("--rates", type=int, nargs="+", default=[10000, 20000, 30000, 40000, 50000, 60000])
    ap.add_argument("--bits", type=int, default=100000)
    ap.add_argument("--modes", type=int, nargs="+", default=[1, 2, 3], help="1 red only, 2 green only, 3 both")
    ap.add_argument("--fast", choices=["auto", "on", "off"], default="auto", help="fast ADC: auto = on above 30 kbit/s")
    ap.add_argument("--rf-red", type=float, default=50000.0, help="red TIA feedback resistance (ohms)")
    ap.add_argument("--rf-green", type=float, default=50000.0, help="green TIA feedback resistance (ohms)")
    ap.add_argument("--no-bit-csv", action="store_true", help="skip the per-bit CSV files (summaries only)")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    rf = [a.rf_red, a.rf_green]
    if any(r > 100000 for r in a.rates):
        sys.exit("Rates must be 100000 or less.")

    ser = serial.Serial(a.port, a.baud, timeout=30)
    time.sleep(2.5)
    ser.reset_input_buffer()

    def send(s):
        ser.write((s + "\n").encode())

    def readline():
        line = ser.readline()
        if not line:
            sys.exit("No answer from the Arduino. Check the port, that ber_logger_fast.ino is uploaded, "
                     "and that the Serial Monitor is closed.")
        return line.decode(errors="ignore").strip()

    def wait_for(prefix):
        while True:
            line = readline()
            if prefix in line:
                return line[line.index(prefix):]

    def read_exact(n):
        data = bytearray()
        while len(data) < n:
            part = ser.read(n - len(data))
            if not part:
                sys.exit("Timed out while receiving data from the Arduino.")
            data += part
        return bytes(data)

    send("p"); wait_for("READY")

    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    outdir = f"{stamp}_{a.label}"
    os.makedirs(outdir, exist_ok=True)
    setup_lines = [f"label: {a.label}", f"date: {stamp}", f"port: {a.port}", f"rates: {a.rates}",
                   f"modes: {[MODE_NAMES[m] for m in a.modes]}", f"bits_per_run: {a.bits}",
                   f"fast_adc: {a.fast}", f"Rf_red_ohm: {a.rf_red}", f"Rf_green_ohm: {a.rf_green}",
                   "threshold: midpoint of mean 1 and mean 0 of each run, per channel",
                   "PRBS-16 x^16+x^14+x^13+x^11+1, red seed 0xACE1, green seed 0x1F35", ""]
    summary, wdm = [], []

    def write_csv(name, rows):
        if rows:
            with open(os.path.join(outdir, name), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader(); w.writerows(rows)

    def save_setup():
        with open(os.path.join(outdir, "setup.txt"), "w") as f:
            f.write("\n".join(setup_lines) + "\n")

    try:
        for rate in a.rates:
            fast = (a.fast == "on") or (a.fast == "auto" and rate > 30000)
            send(f"f {1 if fast else 0}"); wait_for("OK f")
            send("c")
            p = wait_for("CAL").split()
            fine = p[1] == "1"
            vpc = (1.1 if fine else 5.0) / 256.0
            lv = [float(x) for x in p[2:8]]
            dark = [lv[0], lv[1]]; on = [lv[2], lv[5]]; leak = [lv[4], lv[3]]
            sig = [on[c] - dark[c] for c in range(2)]
            static = [xt_db(sig[c], leak[c] - dark[c], 0.5) for c in range(2)]
            print(f"\n=== {rate} bit/s ({'fast' if fast else 'normal'} ADC, {'0-1.1 V' if fine else '0-5 V'} range) ===")
            print(f"Calibration (V): off {dark[0]*vpc:.3f}/{dark[1]*vpc:.3f}  red on {lv[2]*vpc:.3f}/{lv[3]*vpc:.3f}  "
                  f"green on {lv[4]*vpc:.3f}/{lv[5]*vpc:.3f}   (red PD / green PD)")
            setup_lines.append(f"[{rate} bit/s] fast_adc={fast} range={'0-1.1V' if fine else '0-5V'} "
                               f"cal(V) off={dark[0]*vpc:.3f}/{dark[1]*vpc:.3f} redOn={lv[2]*vpc:.3f}/{lv[3]*vpc:.3f} "
                               f"greenOn={lv[4]*vpc:.3f}/{lv[5]*vpc:.3f} static_xt red_rx={static[0]} green_rx={static[1]}")
            save_setup()
            results = {}
            for mode in a.modes:
                send(f"r {rate}"); wait_for("OK r")
                send(f"n {a.bits}"); wait_for("OK n")
                send(f"m {mode}"); wait_for("OK m")
                send("g")
                h = wait_for("RUN").split()
                period, sample_at, post = int(h[2]), int(h[3]), int(h[5])
                print(f"{MODE_NAMES[mode]:10s}: sampling {sample_at/2:.1f} us into each {period/2:.1f} us bit ...",
                      end="", flush=True)
                sent, vr, vg = [], [], []
                late_total, worst_all, lost = 0, 0, 0
                while True:
                    line = readline()
                    if "CHUNK " in line:
                        q = line[line.index("CHUNK "):].split()
                        try:
                            n, first, late, worst, check = (int(q[1]), int(q[2]), int(q[3]), int(q[4]), int(q[5]))
                        except (IndexError, ValueError):
                            continue
                        raw = read_exact(3 * n)
                        if sum(raw) & 0xFFFF != check:
                            lost += n
                            continue
                        sent.extend(raw[:n]); vr.extend(raw[n:2 * n]); vg.extend(raw[2 * n:])
                        late_total += late; worst_all = max(worst_all, worst)
                    elif "DONE" in line:
                        break
                valid = late_total == 0
                nb = len(sent)
                vals = [vr, vg]
                active = [bool(mode & 1), bool(mode & 2)]
                row = {"rate_bps": rate, "actual_rate_bps": round(2e6 / period), "sending": MODE_NAMES[mode],
                       "valid": "VALID" if valid else "INVALID", "late_bits": late_total,
                       "fast_adc": fast, "sample_point_us": sample_at / 2, "bit_period_us": period / 2,
                       "reading_time_us": worst_all / 2, "bits_received": nb, "bits_lost_in_transfer": lost}
                thr, rx = [0.0, 0.0], [None, None]
                res = {}
                for c in range(2):
                    nm = NAMES[c]
                    own = [(s >> c) & 1 for s in sent]
                    other = [(s >> (1 - c)) & 1 for s in sent]
                    key = own if active[c] else other
                    ones = [v for v, k in zip(vals[c], key) if k]
                    zeros = [v for v, k in zip(vals[c], key) if not k]
                    m1, s1, n1, lo1, hi1 = stats(ones)
                    m0, s0, n0, lo0, hi0 = stats(zeros)
                    if active[c]:
                        thr[c] = (m1 + m0) / 2
                        rx[c] = [1 if v > thr[c] else 0 for v in vals[c]]
                        errors = sum(1 for r_, s_ in zip(rx[c], own) if r_ != s_)
                        q = (m1 - m0) / (s1 + s0) if (s1 + s0) > 0 else float("inf")
                        ber = errors / nb if nb else float("nan")
                        res[c] = (errors, q)
                        row.update({f"{nm}_errors": errors, f"{nm}_ber": ber,
                                    f"{nm}_ber_95pct_upper_if_zero": (3 / nb) if errors == 0 and nb else "",
                                    f"{nm}_Q": round(q, 2) if q != float("inf") else "inf",
                                    f"{nm}_v1_mean_V": round(m1 * vpc, 4), f"{nm}_v1_noise_mV": round(s1 * vpc * 1000, 2),
                                    f"{nm}_v1_min_V": round((lo1 or 0) * vpc, 4),
                                    f"{nm}_v0_mean_V": round(m0 * vpc, 4), f"{nm}_v0_noise_mV": round(s0 * vpc * 1000, 2),
                                    f"{nm}_v0_max_V": round((hi0 or 0) * vpc, 4),
                                    f"{nm}_threshold_V": round(thr[c] * vpc, 4),
                                    f"{nm}_i1_mean_uA": round(m1 * vpc / rf[c] * 1e6, 3),
                                    f"{nm}_dynamic_crosstalk_dB": ""})
                    else:
                        rx[c] = [0] * nb
                        floor = max(2 * math.sqrt((s0 * s0 / n0 if n0 else 0) + (s1 * s1 / n1 if n1 else 0)), 0.05)
                        dyn = xt_db(sig[c], m1 - m0, floor)
                        res[c] = (None, dyn)
                        row.update({f"{nm}_errors": "", f"{nm}_ber": "", f"{nm}_ber_95pct_upper_if_zero": "", f"{nm}_Q": "",
                                    f"{nm}_v1_mean_V": round(m1 * vpc, 4), f"{nm}_v1_noise_mV": round(s1 * vpc * 1000, 2),
                                    f"{nm}_v1_min_V": "", f"{nm}_v0_mean_V": round(m0 * vpc, 4),
                                    f"{nm}_v0_noise_mV": round(s0 * vpc * 1000, 2), f"{nm}_v0_max_V": "",
                                    f"{nm}_threshold_V": "", f"{nm}_i1_mean_uA": "",
                                    f"{nm}_dynamic_crosstalk_dB": dyn})
                fname = f"rate_{rate:06d}_{MODE_NAMES[mode]}.csv"
                row["file"] = fname if not a.no_bit_csv else ""
                summary.append(row)
                write_csv("summary.csv", summary)
                if not a.no_bit_csv:
                    with open(os.path.join(outdir, fname), "w", newline="") as f:
                        w = csv.writer(f)
                        w.writerow(["bit", "time_us", "red_sent", "red_V", "red_rx", "green_sent", "green_V", "green_rx", "result"])
                        for i in range(nb):
                            s0_, s1_ = sent[i] & 1, (sent[i] >> 1) & 1
                            ok = (not active[0] or rx[0][i] == s0_) and (not active[1] or rx[1][i] == s1_)
                            w.writerow([i, f"{i * period / 2 + sample_at / 2:.1f}",
                                        s0_, f"{vr[i] * vpc:.4f}", rx[0][i], s1_, f"{vg[i] * vpc:.4f}", rx[1][i],
                                        "OK" if ok else "ERR"])
                results[mode] = res
                msg = []
                for c in range(2):
                    if active[c]:
                        e, q = res[c]
                        bt = f"< {3/nb:.0e} (95%)" if e == 0 else f"{e/nb:.2e}"
                        msg.append(f"{NAMES[c]} {e} err (BER {bt}, Q {q:.1f})")
                    else:
                        msg.append(f"{NAMES[c]} off, crosstalk {res[c][1]} dB")
                print((" " if valid else " INVALID (bits started late) ") + "; ".join(msg) +
                      (f"; {lost} bits lost in USB transfer" if lost else ""))
            if all(m in results for m in (1, 2, 3)):
                def fq(q):
                    return "inf" if q == float("inf") else round(q, 2)

                def pen(x, y):
                    if x in (None, float("inf")) or y in (None, float("inf")) or x <= 0 or y <= 0:
                        return ""
                    return round(20 * math.log10(x / y), 2)
                rv = [r_["valid"] for r_ in summary[-3:]]
                wdm.append({"rate_bps": rate, "all_valid": all(v == "VALID" for v in rv), "fast_adc": fast,
                            "red_errors_alone": results[1][0][0], "red_errors_both": results[3][0][0],
                            "red_Q_alone": fq(results[1][0][1]), "red_Q_both": fq(results[3][0][1]),
                            "red_Q_penalty_dB": pen(results[1][0][1], results[3][0][1]),
                            "green_errors_alone": results[2][1][0], "green_errors_both": results[3][1][0],
                            "green_Q_alone": fq(results[2][1][1]), "green_Q_both": fq(results[3][1][1]),
                            "green_Q_penalty_dB": pen(results[2][1][1], results[3][1][1]),
                            "crosstalk_red_into_green_dB": results[1][1][1],
                            "crosstalk_green_into_red_dB": results[2][0][1],
                            "static_crosstalk_red_into_green_dB": static[1],
                            "static_crosstalk_green_into_red_dB": static[0]})
                write_csv("wdm_summary.csv", wdm)
    except serial.SerialException as e:
        write_csv("summary.csv", summary); write_csv("wdm_summary.csv", wdm); save_setup()
        sys.exit(f"\nLost the USB connection ({e}). Finished runs are saved in {outdir}.")
    save_setup()
    print(f"\nSaved everything in folder: {outdir}")
    ser.close()


if __name__ == "__main__":
    main()
