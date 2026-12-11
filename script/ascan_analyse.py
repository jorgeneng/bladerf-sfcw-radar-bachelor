#!/usr/bin/env python3
"""
ascan_analyse.py - Lag A-scan med "sky"-kalibrering fra SCORA-opptak (rawSamplesSink)

Samme metode som i artikkelen (script/RangingEx.ipynb):
  1. Les ekko (rx) og referanse (ref) for hvert sveip
  2. Matched filter (chirp) eller midling (CW) -> H(f) for hvert frekvenssteg,
     fasekompensert med referansekanalen
  3. Trekk fra tom-maalingen ("sky"): H_maal - H_tom
  4. IFFT -> range-profil i dB, x-akse i meter

Bruk (lovlig 2,4 GHz-oppsett, 40 x 2 MHz):
  python3 ascan_analyse.py --tom data/tom --maal data/maal_2m data/maal_3m --freq-step 2e6
  python3 ascan_analyse.py --tom data/tom --maal data/maal_2m --freq-step 2e6 --skip-first 1 --rmin 2 --offset 0.5
  python3 ascan_analyse.py --tom data/tom --maal data/maal_4m --freq-step 11.75e6 --rmin 2.5 --rmax 8

Med driftkurve og margin (tom-maaling tatt til slutt i feltprosedyren):
  python3 ascan_analyse.py --tom data/tomstart --tom-slutt data/tomslutt \
      --maal data/ref_4m85 data/person_4m85 --freq-step 5e6 --rmin 3

--freq-step er PAAKREVD: den lagres ikke i _meta.json, og feil verdi gir feil avstandsakse.

Test paa forfatternes egne opptak (de brukte 5 MHz steg i disse):
  python3 ascan_analyse.py --tom script/freeSpace_0 \
      --maal script/freeSpace_1 script/freeSpace_2 script/freeSpace_3 --freq-step 5e6
  -> topper paa ca. 3.5, 6.8 og 10.3 m (artikkelen: 3.54, 6.85, 10.39 m)

--tom / --maal er file_prefix fra rawSamplesSink (uten _rx_0.dat).
Alle sveip som finnes for et prefiks (_rx_0, _rx_1, ...) midles automatisk.
"""

import argparse
import glob
import json
import os
import re

import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import chirp, correlate

C = 3e8


def load_meta(prefix):
    path = prefix + "_meta.json"
    if not os.path.exists(path):
        raise FileNotFoundError(f"Fant ikke {path}")
    with open(path) as f:
        return json.load(f)


def sweep_indices(prefix):
    files = glob.glob(prefix + "_rx_*.dat")
    idx = []
    for f in files:
        m = re.search(r"_rx_(\d+)\.dat$", f)
        if m:
            idx.append(int(m.group(1)))
    return sorted(idx)


def channel_response(rx, ref, meta):
    """Returnerer (H(f), kvalitet) for ett sveip.
    kvalitet = andel frekvenssteg der referansepulsen faktisk er tilstede (0..1)."""
    n = meta["num_steps"]
    L = meta["recv_buf_len"]
    rx = rx.reshape(n, L)
    ref = ref.reshape(n, L)
    H = np.zeros(n, dtype=np.complex128)
    ref_peak = np.zeros(n)
    ref_floor = np.zeros(n)

    if meta.get("isChirp", False):
        fs = meta["samp_rate"]
        B = meta["chirp_bandwidth"]
        t = np.arange(L) / fs
        local = chirp(t, f0=-B / 2, f1=B / 2, t1=L / fs, method="linear").astype(np.complex64)
        for i in range(n):
            cor_ref = correlate(ref[i], local, mode="same")
            mag = np.abs(cor_ref)
            k = np.argmax(mag)                       # topp i referansen (sterk, via kabel)
            ref_peak[i], ref_floor[i] = mag[k], np.median(mag)
            cor_rx = correlate(rx[i], local, mode="same")
            H[i] = cor_rx[k] / (cor_ref[k] + 1e-12)  # samme indeks for ekko
        ok = ref_peak > 10 * ref_floor               # komprimert puls >= 20 dB over gulvet
    else:
        for i in range(n):
            p = np.abs(ref[i]) ** 2
            ref_peak[i], ref_floor[i] = np.mean(p), np.median(p)
            H[i] = np.mean(rx[i] * np.conj(ref[i])) / (np.mean(p) + 1e-12)
        ok = ref_peak > 0
    return H, float(np.mean(ok)), float(np.median(ref_peak))


def mean_response(prefix, meta, max_sweeps=None, skip_first=0, min_quality=0.9):
    idx = sweep_indices(prefix)
    if not idx:
        raise FileNotFoundError(f"Ingen {prefix}_rx_*.dat funnet")
    idx = idx[skip_first:]
    if max_sweeps:
        idx = idx[:max_sweeps]
    res = []
    for i in idx:
        rx = np.fromfile(f"{prefix}_rx_{i}.dat", np.complex64)
        ref = np.fromfile(f"{prefix}_ref_{i}.dat", np.complex64)
        res.append((i,) + channel_response(rx, ref, meta))

    # Forkast sveip der referansen mangler eller er mye svakere enn i de beste sveipene
    best = max(r[3] for r in res)
    kept = []
    name = os.path.basename(prefix)
    for i, H, q, lvl in res:
        good = q >= min_quality and lvl >= 0.3 * best
        kept.append(H) if good else None
        print(f"  {name} sveip {i}: referanse tilstede i {q*100:3.0f} % av stegene, "
              f"nivaa {20*np.log10(lvl/best+1e-12):6.1f} dB  ->  {'OK' if good else 'FORKASTET'}")
    if not kept:
        raise RuntimeError(f"Ingen gode sveip i {prefix} (referansen mangler i alle)")
    return np.mean(kept, axis=0), len(kept), kept


def peak_in_mask(a, mask):
    """Indeks til sterkeste topp innenfor mask."""
    return int(np.argmax(np.where(mask, a, -np.inf)))


def sweep_spread(kept, H_tom, mask, rng):
    """Finn toppen i hvert enkelt sveip (kalibrert med midlet tom-maaling hvis gitt).
    Returnerer (avstander, nivaaer) som arrays."""
    r, lvl = [], []
    for H_i in kept:
        a_i = to_ascan_db(H_i - H_tom) if H_tom is not None else to_ascan_db(H_i)
        k = peak_in_mask(a_i, mask)
        r.append(rng[k])
        lvl.append(a_i[k])
    return np.array(r), np.array(lvl)


def fmt_spread(x, unit, dec):
    if len(x) < 2:
        return f"{x[0]:.{dec}f} {unit} (bare 1 sveip, ingen spredning)"
    return f"{np.mean(x):.{dec}f} +- {np.std(x, ddof=1):.{dec}f} {unit}"


def to_ascan_db(H):
    w = np.hamming(len(H))
    a = np.fft.ifft(H * w)
    return 20 * np.log10(np.abs(a) + 1e-12)


HOVER_CODE = '''
# Musepeker-avlesning (krever: pip install --user --break-system-packages mplcursors)
try:
    import mplcursors
    cur = mplcursors.cursor([l for ax in fig.axes for l in ax.lines], hover=True)

    @cur.connect("add")
    def _(sel):
        x, y = sel.target
        sel.annotation.set_text(f"{sel.artist.get_label()}\\n{x:.2f} m\\n{y:.1f} dB")
except ImportError:
    pass
'''


def write_plot_script(fig, path):
    """Skriv et selvstendig .py-skript med dataene innebygd som tegner figuren paa nytt."""
    def lst(a):
        return "[" + ", ".join(f"{v:.4g}" for v in a) + "]"

    w, h = fig.get_size_inches()
    out = ["#!/usr/bin/env python3",
           f'"""Figur lagret av scora_ascan.py. Kjoer: python3 {os.path.basename(path)}"""',
           "import matplotlib.pyplot as plt", "",
           f"fig, axes = plt.subplots({len(fig.axes)}, 1, figsize=({w:.1f}, {h:.1f}), sharex=True)",
           "axes = list(axes) if hasattr(axes, '__len__') else [axes]", ""]
    for i, ax in enumerate(fig.axes):
        out.append(f"ax = axes[{i}]")
        for ln in ax.lines:
            x, y = ln.get_xdata(), ln.get_ydata()
            out.append(f"ax.plot({lst(x)},\n        {lst(y)},\n"
                       f"        label={ln.get_label()!r}, color={ln.get_color()!r}, "
                       f"linestyle={ln.get_linestyle()!r}, linewidth={ln.get_linewidth():g})")
        for t in ax.texts:
            if hasattr(t, "xy"):
                out.append(f"ax.annotate({t.get_text()!r}, {tuple(float(v) for v in t.xy)}, "
                           f"textcoords='offset points', xytext=(5, 5), color={t.get_color()!r})")
        out.append(f"ax.set_title({ax.get_title()!r})")
        out.append(f"ax.set_ylabel({ax.get_ylabel()!r})")
        if ax.get_xlabel():
            out.append(f"ax.set_xlabel({ax.get_xlabel()!r})")
        out.append(f"ax.set_xlim{tuple(float(v) for v in ax.get_xlim())}")
        out.append("ax.grid(True, linestyle=':')")
        out.append("ax.legend(fontsize=8)")
        out.append("ax.tick_params(labelbottom=True)")
        out.append("")
    out.append("fig.tight_layout()")
    out.append(HOVER_CODE)
    out.append("plt.show()")
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--tom", default=None, help="file_prefix for maaling uten maal (sky). Kan utelates: da vises bare ukalibrert plott")
    p.add_argument("--maal", nargs="+", required=True, help="file_prefix for maalinger med maal")
    p.add_argument("--tom-slutt", default=None,
                   help="file_prefix for tom-maaling tatt til slutt. Gir driftkurve (tom slutt - tom start) "
                        "og margin (maal over drift) i dB. Krever --tom")
    p.add_argument("--freq-step", type=float, required=True,
                   help="frekvenssteg i Hz (2e6 for lovlig 2,4 GHz-oppsett). Paakrevd: lagres ikke i _meta.json")
    p.add_argument("--offset", type=float, default=0.0,
                   help="fast avstandsforskyvning i m som trekkes fra (finn den med et maal paa kjent avstand)")
    p.add_argument("--margin-vindu", type=float, default=0.5,
                   help="halv bredde (m) paa vinduet rundt maaltoppen der sterkeste drift finnes "
                        "for margin-tallet (standard 0.5 = +-0.5 m)")
    p.add_argument("--max-sweeps", type=int, default=None, help="bruk bare de N foerste sveipene")
    p.add_argument("--skip-first", type=int, default=0,
                   help="hopp over de N foerste sveipene (f.eks. 1: foerste sveip har ofte timeout)")
    p.add_argument("--min-quality", type=float, default=0.9,
                   help="minste andel steg med gyldig referanse for at et sveip brukes (0-1)")
    p.add_argument("--rmin", type=float, default=0.3,
                   help="ignorer topper naermere enn dette (m) ved toppsoek")
    p.add_argument("--rmax", type=float, default=None,
                   help="ignorer topper lenger unna enn dette (m) ved toppsoek. "
                        "Som --rmin gjelder den avstanden FOER offset er trukket fra")
    p.add_argument("--ut", default="ascan.png", help="filnavn for plottet")
    args = p.parse_args()

    meta = load_meta(args.tom if args.tom else args.maal[0])
    n = meta["num_steps"]
    dR = C / (2 * n * args.freq_step)
    rng = np.arange(n) * dR - args.offset
    mask = (np.arange(n) * dR) >= args.rmin
    if args.rmax is not None:
        if args.rmax <= args.rmin:
            p.error("--rmax maa vaere stoerre enn --rmin")
        mask &= (np.arange(n) * dR) <= args.rmax
        print(f"Soekeomraade: {args.rmin:g}-{args.rmax:g} m foer offset "
              f"({args.rmin-args.offset:.2f}-{args.rmax-args.offset:.2f} m etter offset)")
    print(f"Frekvensplan: {meta['start_freq']/1e9:.3f} GHz + {n} x {args.freq_step/1e6:g} MHz"
          f"  ->  bin {dR*100:.1f} cm, maks {n*dR:.1f} m")

    if args.tom:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 8), sharex=True)
    else:
        fig, ax1 = plt.subplots(1, 1, figsize=(9, 4.5))
        ax2 = None
    if args.tom_slutt and not args.tom:
        p.error("--tom-slutt krever --tom")

    H_tom = None
    a_drift = None
    if args.tom:
        H_tom, n_tom, _ = mean_response(args.tom, meta, args.max_sweeps, args.skip_first, args.min_quality)
        a_tom = to_ascan_db(H_tom)
        print(f"Tom-maaling: {n_tom} sveip. Sterkeste topp uten kalibrering paa {rng[np.argmax(a_tom)]:.2f} m")
        ax1.plot(rng, a_tom, color="0.5", label=f"Tomt rom ({n_tom} sveip)")
    else:
        print("Ingen --tom oppgitt: viser bare ukalibrert profil (lekkasje og rommet er med).")

    if args.tom_slutt:
        H_ts, n_ts, _ = mean_response(args.tom_slutt, meta, args.max_sweeps, args.skip_first, args.min_quality)
        a_drift = to_ascan_db(H_ts - H_tom)
        k_d = peak_in_mask(a_drift, mask)
        drift_max = a_drift[k_d]
        print(f"Drift (tom slutt - tom start, {n_ts} sveip): sterkeste drift i soekeomraadet "
              f"{drift_max:.1f} dB paa {rng[k_d]:.2f} m")
        ax2.plot(rng, a_drift, color="0.6", linestyle="--", linewidth=1,
                 label="Drift (tom slutt - tom start)")

    for prefix in args.maal:
        H, n_sw, kept = mean_response(prefix, meta, args.max_sweeps, args.skip_first, args.min_quality)
        a_raw = to_ascan_db(H)
        name = os.path.basename(prefix)
        ax1.plot(rng, a_raw, label=f"{name} ({n_sw} sveip)")
        a_show = to_ascan_db(H - H_tom) if H_tom is not None else a_raw
        ax = ax2 if H_tom is not None else ax1
        if H_tom is not None:
            line, = ax2.plot(rng, a_show, label=name)
        else:
            line = ax1.lines[-1]
        k = peak_in_mask(a_show, mask)
        snr = a_show[k] - np.median(a_show)
        print(f"{name}: sterkeste topp paa {rng[k]:.2f} m, {a_show[k]:.1f} dB, ~{snr:.1f} dB over median")

        # Spredning: topp i hvert enkelt sveip
        r_sw, l_sw = sweep_spread(kept, H_tom, mask, rng)
        print(f"  Per sveip ({len(kept)} stk): avstand {fmt_spread(r_sw, 'm', 2)}, "
              f"nivaa {fmt_spread(l_sw, 'dB', 1)}")

        # Margin over drift
        etikett = f"{rng[k]:.2f} m"
        if a_drift is not None:
            hw = int(round(args.margin_vindu / dR))
            lo, hi = max(0, k - hw), min(n, k + hw + 1)
            drift_vindu = np.max(a_drift[lo:hi])
            margin_vindu = a_show[k] - drift_vindu
            print(f"  Margin over drift: {margin_vindu:.1f} dB over sterkeste drift innen "
                  f"+-{args.margin_vindu:g} m  <- bruk dette tallet")
            print(f"    (til sammenligning: margin {a_show[k] - a_drift[k]:.1f} dB mot driften paa samme avstand som maalet "
                  f"(for optimistisk), margin {a_show[k] - drift_max:.1f} dB mot sterkeste drift fra rmin og ut (for streng))")
            etikett += f", margin {margin_vindu:.1f} dB"
        ax.annotate(etikett, (rng[k], a_show[k]), textcoords="offset points",
                    xytext=(5, 5), color=line.get_color())

    ax1.set_title("Uten kalibrering")
    if ax2 is not None:
        ax2.set_title('Med "sky"-kalibrering (maal - tomt rom)')
    for ax in ((ax1, ax2) if H_tom is not None else (ax1,)):
        ax.set_ylabel("Amplitude (dB)")
        ax.grid(True, linestyle=":")
        ax.legend(fontsize=8)
    xlab = "Avstand (m)" + (f"  [forskyvning {args.offset:.2f} m trukket fra]" if args.offset else "")
    (ax2 if H_tom is not None else ax1).set_xlabel(xlab)
    ax1.set_xlim(rng[0], rng[-1])
    ax1.tick_params(labelbottom=True)
    fig.tight_layout()
    fig.savefig(args.ut, dpi=150)
    print(f"Plott lagret som {args.ut}")

    # Lagre figuren som et eget .py-skript (kjoer det for aa aapne grafen igjen)
    py_fil = os.path.splitext(args.ut)[0] + ".py"
    write_plot_script(fig, py_fil)
    print(f"Interaktiv figur lagret som {py_fil}  (aapne med: python3 {py_fil})")

    # Musepeker-avlesning (krever: pip install mplcursors)
    try:
        import mplcursors
        cur = mplcursors.cursor([l for ax in fig.axes for l in ax.lines], hover=True)

        @cur.connect("add")
        def _(sel):
            x, y = sel.target
            sel.annotation.set_text(f"{sel.artist.get_label()}\n{x:.2f} m\n{y:.1f} dB")
    except ImportError:
        print("Tips: 'pip install mplcursors' gir verdier naar du holder musa over kurvene.")
    plt.show()


if __name__ == "__main__":
    main()
