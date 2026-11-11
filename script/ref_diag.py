#!/usr/bin/env python3
"""
ref_diag.py - hvorfor blir referansepulsen utydelig i senere sweep?

Viser for hvert steg i hvert sweep:
  - topp: hoeyden paa den komprimerte referansetoppen (matched filter)
  - stoey: median av korrelasjonen (bakgrunn)
  - effekt: gjennomsnittlig |ref|^2 i hele mottaksvinduet (raa signalstyrke)

Og tegner raa |ref| for samme steg i hvert sweep oppaa hverandre, slik at du ser
om pulsen er hel, avkuttet, svakere eller borte.

Tolkning:
  - topp faller, stoey uendret, effekt faller  -> pulsen sendes svakere/kortere eller ikke
  - topp uendret, stoey stiger                 -> mer stoey/interferens
  - |ref|-kurven kortere i senere sweep         -> pulsen kuttes (start eller slutt mangler)

Bruk:
  python3 ref_diag.py --prefiks ~/bladerf_sfcw_radar/data/20261110_FIX/test --steg 10 100
"""

import argparse
import glob
import json
import re

import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import chirp, correlate


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--prefiks", required=True, help="file_prefix (uten _ref_0.dat)")
    p.add_argument("--steg", type=int, nargs="+", default=[10, 100], help="steg aa tegne raasignal for")
    p.add_argument("--ut", default="ref_diag.png", help="filnavn for plottet")
    args = p.parse_args()

    with open(args.prefiks + "_meta.json") as f:
        meta = json.load(f)
    n, L = meta["num_steps"], meta["recv_buf_len"]
    Lp = meta.get("burst_len", L)
    fs, B = meta["samp_rate"], meta["chirp_bandwidth"]
    t = np.arange(Lp) / fs
    local = chirp(t, f0=-B / 2, f1=B / 2, t1=Lp / fs, method="linear").astype(np.complex64)

    sweeps = sorted(int(re.search(r"_ref_(\d+)\.dat$", f).group(1))
                    for f in glob.glob(args.prefiks + "_ref_*.dat"))

    data = {}
    print(f"{'sweep':>5} {'topp (median)':>14} {'stoey (median)':>15} {'effekt (median)':>16} {'topp/stoey':>11}")
    for s in sweeps:
        ref = np.fromfile(f"{args.prefiks}_ref_{s}.dat", np.complex64).reshape(n, L)
        peak = np.zeros(n)
        noise = np.zeros(n)
        power = np.mean(np.abs(ref) ** 2, axis=1)
        for i in range(n):
            mag = np.abs(correlate(ref[i], local, mode="same"))
            peak[i] = mag.max()
            noise[i] = np.median(mag)
        data[s] = (ref, peak, noise, power)
        print(f"{s:5d} {np.median(peak):14.3g} {np.median(noise):15.3g} {np.median(power):16.3g} "
              f"{np.median(peak / noise):11.1f}")

    fig, axes = plt.subplots(2, 1 + len(args.steg), figsize=(5 * (1 + len(args.steg)), 7))
    # venstre kolonne: topp, stoey og effekt mot pulsnummer
    for s in sweeps:
        _, peak, noise, power = data[s]
        x = s * n + np.arange(n)
        axes[0, 0].semilogy(x, peak, ".", ms=3, label=f"sweep {s}")
        axes[0, 0].semilogy(x, noise, "x", ms=2, color="gray")
        axes[1, 0].semilogy(x, power, ".", ms=3)
    axes[0, 0].set_title("Topp (prikk) og stoey (x) i korrelasjonen")
    axes[0, 0].legend(fontsize=7)
    axes[1, 0].set_title("Effekt i mottaksvinduet")
    axes[1, 0].set_xlabel("Pulsnummer siden oppstart")
    for ax in axes[:, 0]:
        ax.grid(True, linestyle=":")

    # oevrige kolonner: raa |ref| og korrelasjon for valgte steg, alle sweep oppaa hverandre
    for j, k in enumerate(args.steg, start=1):
        for s in sweeps:
            ref = data[s][0]
            axes[0, j].plot(np.abs(ref[k]), lw=0.8, label=f"sweep {s}")
            axes[1, j].plot(np.abs(correlate(ref[k], local, mode="same")), lw=0.8)
        axes[0, j].set_title(f"Raa |ref|, steg {k}")
        axes[1, j].set_title(f"Korrelasjon, steg {k}")
        axes[1, j].set_xlabel("Sample i mottaksvinduet")
        axes[0, j].legend(fontsize=7)
        for ax in axes[:, j]:
            ax.grid(True, linestyle=":")

    fig.tight_layout()
    fig.savefig(args.ut, dpi=130)
    print(f"\nPlott lagret som {args.ut}")
    plt.show()


if __name__ == "__main__":
    main()
