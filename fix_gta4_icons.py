#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RadioNX asset optimizer.
  import   : D:\Stol\GTA5 -> stations\4_<mount>.png (rename + trim + resize)
  optimize : stations/ -> 384, games/*_logo* -> 192, games/* -> 256
Запуск:  py opt_assets.py all
Просмотр: py opt_assets.py all --dry-run
"""
import argparse, shutil, sys
from pathlib import Path
from datetime import datetime

try:
    from PIL import Image
except ImportError:
    sys.exit("Нужен Pillow:  py -m pip install --upgrade Pillow")

MAP = {
    "electro-choc":          "4_dance_mix",
    "fusion-fm":             "4_fusion_fm",
    "if99":                  "4_afro_beat",
    "integrity-2-0":         "4_lazlow",
    "jazz-nation-radio":     "4_jazz_nation",
    "k109-the-studio":       "4_k109_the_studio",
    "liberty-city-hardcore": "4_hardcore",
    "liberty-rock-radio":    "4_liberty_rock",
    "massive-b-soundsystem": "4_bobby_konders",
    "public-liberty-radio":  "4_plr",
    "radio-broker":          "4_dance_rock",
    "ramjam-fm":             "4_ramjamfm",
    "san-juan-sounds":       "4_san_juan_sounds",
    "self-actualization-fm": "4_meditation",
    "the-beat-102-7":        "4_beat_95",
    "the-classics-104-1":    "4_ny_classics",
    "the-journey":           "4_classical_ambient",
    "the-vibe-98-8":         "4_the_vibe",
    "tuff-gong-radio":       "4_babylon",
    "vice-city-fm":          "4_vcfm",
    "vladivostok-fm":        "4_vladivostok",
    "wktt-radio":            "4_wktt",
}
EXTS = (".png", ".webp", ".jpg", ".jpeg")


def norm(s):
    return s.strip().lower().replace("_", "-").replace(" ", "-")


def trim_alpha(im, thresh=10):
    """Как gtaTrimAlpha() в коде: альфа > 10."""
    a = im.getchannel("A")
    box = a.point(lambda v: 255 if v > thresh else 0).getbbox()
    return im.crop(box) if box else im


def resize_rgba(im, size):
    """Premultiply -> LANCZOS -> unpremultiply: без каймы по краям."""
    w, h = im.size
    if max(w, h) <= size:
        return im
    r, g, b, a = im.split()
    black = Image.new("L", im.size, 0)
    prem = Image.merge("RGBA", (Image.composite(r, black, a),
                                Image.composite(g, black, a),
                                Image.composite(b, black, a), a))
    prem.thumbnail((size, size), Image.LANCZOS)
    out = []
    for R, G, B, A in prem.getdata():
        if A == 0:
            out.append((0, 0, 0, 0))
        elif A == 255:
            out.append((R, G, B, 255))
        else:
            f = 255.0 / A
            out.append((min(255, int(R * f + .5)),
                        min(255, int(G * f + .5)),
                        min(255, int(B * f + .5)), A))
    res = Image.new("RGBA", prem.size)
    res.putdata(out)
    return res


def process(src, dst, size, do_trim, colors, dry):
    old_bytes = src.stat().st_size if src.exists() else 0
    with Image.open(src) as im0:
        im = im0.convert("RGBA")
        w0, h0 = im.size
        if do_trim:
            im = trim_alpha(im)
        im = resize_rgba(im, size)
        w1, h1 = im.size
        save = im
        if colors:
            try:
                save = im.quantize(colors=colors, method=2)
            except Exception:
                save = im
        if dry:
            new_bytes = old_bytes
        else:
            dst.parent.mkdir(parents=True, exist_ok=True)
            save.save(dst, "PNG", optimize=True)
            new_bytes = dst.stat().st_size
            # не даём файлу вырасти
            if old_bytes and new_bytes > old_bytes and (w0, h0) == (w1, h1):
                shutil.copy2(src, dst)
                new_bytes = old_bytes
    return w0, h0, w1, h1, old_bytes, new_bytes


def kb(n):
    return f"{n/1024:.0f}K"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["import", "optimize", "all"])
    ap.add_argument("--src", default=r"D:\Stol\GTA5")
    ap.add_argument("--root", default=r"C:\dev\RadioSphereNX\assets\gta")
    ap.add_argument("--stations", type=int, default=384)
    ap.add_argument("--covers", type=int, default=256)
    ap.add_argument("--logos", type=int, default=192)
    ap.add_argument("--colors", type=int, default=0, help="0=без квантизации; 256 = ещё -50%% веса")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    root = Path(a.root)
    st_dir = root / "stations"
    gm_dir = root / "games"
    if not st_dir.is_dir():
        sys.exit(f"[!] нет папки {st_dir}")

    print(f"ROOT     : {root}")
    print(f"sizes    : stations={a.stations}  covers={a.covers}  logos={a.logos}")
    print(f"colors   : {a.colors or 'off (lossless)'}")
    print(f"mode     : {a.mode}{'  [DRY-RUN]' if a.dry_run else ''}\n")

    backup = root / ("_backup_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
    jobs = []          # (src, dst, size, trim, tag)

    if a.mode in ("import", "all"):
        src_dir = Path(a.src)
        if not src_dir.is_dir():
            sys.exit(f"[!] нет папки {src_dir}")
        have = {norm(p.stem): p for p in src_dir.iterdir()
                if p.is_file() and p.suffix.lower() in EXTS}
        missing = []
        for new, target in MAP.items():
            p = have.get(norm(new))
            if p:
                jobs.append((p, st_dir / (target + ".png"), a.stations, True, "IV"))
            else:
                missing.append(new)
        if missing:
            print("[!] нет исходников:", ", ".join(missing), "\n")
        used = {id(p) for p, *_ in jobs}
        extra = [p.name for p in have.values() if id(p) not in used]
        if extra:
            print("[i] лишнее в источнике:", ", ".join(sorted(extra)), "\n")

    done_dst = {d for _, d, *_ in jobs}
    if a.mode in ("optimize", "all"):
        for p in sorted(st_dir.glob("*.png")):
            if p in done_dst:
                continue
            jobs.append((p, p, a.stations, True, "st"))
        if gm_dir.is_dir():
            for p in sorted(gm_dir.glob("*.png")):
                is_logo = "_logo" in p.stem.lower()
                jobs.append((p, p, a.logos if is_logo else a.covers,
                             False, "logo" if is_logo else "cover"))

    if not jobs:
        sys.exit("[!] нечего делать")

    if not a.dry_run:
        backup.mkdir(parents=True, exist_ok=True)
        for s, d, *_ in jobs:
            if d.exists():
                rel = d.relative_to(root) if str(d).startswith(str(root)) else Path(d.name)
                b = backup / rel
                b.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(d, b)
        print(f"[i] бэкап: {backup}\n")

    tot_old = tot_new = 0
    print(f"{'':<5}{'file':<34}{'was':>13}{'now':>13}{'weight':>16}")
    for s, d, size, trim, tag in jobs:
        w0, h0, w1, h1, b0, b1 = process(s, d, size, trim, a.colors, a.dry_run)
        tot_old += b0
        tot_new += b1
        print(f"{tag:<5}{d.name:<34}{f'{w0}x{h0}':>13}{f'{w1}x{h1}':>13}"
              f"{f'{kb(b0)} -> {kb(b1)}':>16}")

    print(f"\nитого: {kb(tot_old)} -> {kb(tot_new)}"
          f"  ({100 - tot_new * 100 // max(1, tot_old)}% экономии), файлов: {len(jobs)}")

    for dead in ("covers", "fonts"):
        p = root / dead
        if p.is_dir():
            sz = sum(f.stat().st_size for f in p.rglob("*") if f.is_file())
            print(f"[!] {dead}/ = {kb(sz)} — код это НЕ читает, можно убрать из romfs")

    if a.dry_run:
        print("\nDRY-RUN: ничего не записано.")
    else:
        print("\nДальше: make  (ромfs пересоберётся)")


if __name__ == "__main__":
    main()