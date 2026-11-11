#!/usr/bin/env python3
"""
drift_sjekk.py - maal TX-driften per sweep fra SCORA-opptak (rawSamplesSink).

For hvert sweep og hvert frekvenssteg finnes posisjonen k til den komprimerte
referansepulsen (matched filter med chirpen). Uten drift er k omtrent lik i alle
steg og alle sweep. Med drift vokser k ca. 2 samples per puls.

Bruk:
  python3 drift_sjekk.py --prefiks data/20261110_FIX/test_med_fiks
  python3 drift_sjekk.py --prefiks data/.../uten_fiks data/.../med_fiks --ut drift.png

Utskriften viser per sweep: k i foerste og siste steg, stigning (samples/puls)
og andel steg der referansen er tydelig. Plottet viser k for alle pulser.
"""

import argparse
import glob
import json
import os
import re

import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import chirp, correlate


def load_meta(prefix):
    with open(prefix + "_meta.json") as f:
        return json.load(f)


def sweep_indices(prefix):
    idx = []
    for f in glob.glob(prefix + "_ref_*.dat"):
        m = re.search(r"_ref_(\d+)\.dat$", f)
        if m:
            idx.append(int(m.group(1)))
    return sorted(idx)


def ref_positions(prefix):
    meta = load_meta(prefix)
    n, L = meta["num_steps"], meta["recv_buf_len"]
    Lp = meta.get("burst_len", L)  # pulslengde (replikaen skal ha pulslengden)
    fs, B = meta["samp_rate"], meta["chirp_bandwidth"]
    t = np.arange(Lp) / fs
    local = chirp(t, f0=-B / 2, f1=B / 2, t1=Lp / fs, method="linear").astype(np.complex64)
    out = []
    for s in sweep_indices(prefix):
        ref = np.fromfile(f"{prefix}_ref_{s}.dat", np.complex64).reshape(n, L)
        k = np.zeros(n)
        ok = np.zeros(n, dtype=bool)
        for i in range(n):
            mag = np.abs(correlate(ref[i], local, mode="same"))
            k[i] = np.argmax(mag)
            ok[i] = mag.max() > 10 * np.median(mag)
        out.append((s, k, ok))
    return meta, out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--prefiks", nargs="+", required=True, help="file_prefix (uten _ref_0.dat)")
    p.add_argument("--ut", default="drift.png", help="filnavn for plottet")
    args = p.parse_args()

    fig, ax = plt.subplots(figsize=(10, 4.5))
    for prefix in args.prefiks:
        meta, sweeps = ref_positions(prefix)
        n = meta["num_steps"]
        name = os.path.basename(prefix)
        print(f"\n{name}: {len(sweeps)} sweep x {n} steg, recv_buf_len {meta['recv_buf_len']}")
        for s, k, ok in sweeps:
            good = ok.sum()
            slope = np.polyfit(np.arange(n)[ok], k[ok], 1)[0] if good > 2 else float("nan")
            print(f"  sweep {s:2d}: k foerste/siste = {k[0]:6.0f} / {k[-1]:6.0f}, "
                  f"stigning {slope:5.2f} samples/puls, tydelig ref i {100*good/n:3.0f} % av stegene")
            x = s * n + np.arange(n)
            ax.plot(x[ok], k[ok], ".", ms=3, label=f"{name} sweep {s}" if s == sweeps[0][0] else None)
    ax.set_xlabel("Pulsnummer siden oppstart")
    ax.set_ylabel("Referansetopp k (sample)")
    ax.set_title("TX-drift: posisjon til referansepulsen")
    ax.grid(True, linestyle=":")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(args.ut, dpi=150)
    print(f"\nPlott lagret som {args.ut}")
    plt.show()


if __name__ == "__main__":
    main()
