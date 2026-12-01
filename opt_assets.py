import argparse, shutil, sys
from pathlib import Path
from datetime import datetime
try:
    from PIL import Image
except ImportError:
    sys.exit("Pillow missing: py -m pip install --upgrade Pillow")
try:
    RESAMPLE = Image.Resampling.LANCZOS
except AttributeError:
    RESAMPLE = Image.LANCZOS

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
    a = im.getchannel("A")
    box = a.point(lambda v: 255 if v > thresh else 0).getbbox()
    return im.crop(box) if box else im

def resize_rgba(im, size):
    w, h = im.size
    if max(w, h) <= size:
        return im
    r, g, b, a = im.split()
    black = Image.new("L", im.size, 0)
    prem = Image.merge("RGBA", (Image.composite(r, black, a),
                                Image.composite(g, black, a),
                                Image.composite(b, black, a), a))
    prem.thumbnail((size, size), RESAMPLE)
    src = prem.tobytes()
    out = bytearray(len(src))
    for i in range(0, len(src), 4):
        A = src[i + 3]
        if A == 0:
            continue
        if A == 255:
            out[i] = src[i]; out[i+1] = src[i+1]; out[i+2] = src[i+2]; out[i+3] = 255
        else:
            f = 255.0 / A
            out[i]   = min(255, int(src[i]   * f + 0.5))
            out[i+1] = min(255, int(src[i+1] * f + 0.5))
            out[i+2] = min(255, int(src[i+2] * f + 0.5))
            out[i+3] = A
    return Image.frombytes("RGBA", prem.size, bytes(out))

def process(src, dst, size, do_trim, colors, dry):
    old = src.stat().st_size if src.exists() else 0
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
            new = old
        else:
            dst.parent.mkdir(parents=True, exist_ok=True)
            save.save(dst, "PNG", optimize=True)
            new = dst.stat().st_size
            if old and new > old and (w0, h0) == (w1, h1):
                shutil.copy2(src, dst)
                new = old
    return w0, h0, w1, h1, old, new

def kb(n):
    return str(int(n / 1024)) + "K"

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["import", "optimize", "all"])
    ap.add_argument("--src", default=r"D:\Stol\GTA5")
    ap.add_argument("--root", default=r"C:\dev\RadioSphereNX\assets\gta")
    ap.add_argument("--stations", type=int, default=384)
    ap.add_argument("--covers", type=int, default=256)
    ap.add_argument("--logos", type=int, default=192)
    ap.add_argument("--colors", type=int, default=0)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    root = Path(a.root)
    st_dir = root / "stations"
    gm_dir = root / "games"
    if not st_dir.is_dir():
        sys.exit("no folder: " + str(st_dir))

    print("ROOT   : " + str(root))
    print("sizes  : stations=%d covers=%d logos=%d" % (a.stations, a.covers, a.logos))
    print("colors : " + (str(a.colors) if a.colors else "off (lossless)"))
    print("mode   : " + a.mode + ("  [DRY-RUN]" if a.dry_run else "") + "\n")

    jobs = []
    if a.mode in ("import", "all"):
        sd = Path(a.src)
        if not sd.is_dir():
            sys.exit("no folder: " + str(sd))
        have = {}
        for p in sd.iterdir():
            if p.is_file() and p.suffix.lower() in EXTS:
                have[norm(p.stem)] = p
        missing = []
        for new, target in MAP.items():
            p = have.get(norm(new))
            if p:
                jobs.append((p, st_dir / (target + ".png"), a.stations, True, "IV"))
            else:
                missing.append(new)
        if missing:
            print("[!] missing sources: " + ", ".join(missing) + "\n")
        used = set(id(p) for p, *_ in jobs)
        extra = [p.name for p in have.values() if id(p) not in used]
        if extra:
            print("[i] unused in source: " + ", ".join(sorted(extra)) + "\n")

    done = set(d for _, d, *_ in jobs)
    if a.mode in ("optimize", "all"):
        for p in sorted(st_dir.glob("*.png")):
            if p in done:
                continue
            jobs.append((p, p, a.stations, True, "st"))
        if gm_dir.is_dir():
            for p in sorted(gm_dir.glob("*.png")):
                logo = "_logo" in p.stem.lower()
                jobs.append((p, p, a.logos if logo else a.covers, False,
                             "logo" if logo else "cover"))

    if not jobs:
        sys.exit("nothing to do")

    if not a.dry_run:
        backup = root / ("_backup_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        backup.mkdir(parents=True, exist_ok=True)
        for s, d, *_ in jobs:
            if d.exists():
                try:
                    rel = d.relative_to(root)
                except ValueError:
                    rel = Path(d.name)
                b = backup / rel
                b.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(d, b)
        print("[i] backup: " + str(backup) + "\n")

    to = tn = 0
    print("%-5s%-34s%13s%13s%16s" % ("", "file", "was", "now", "weight"))
    for s, d, size, trim, tag in jobs:
        w0, h0, w1, h1, b0, b1 = process(s, d, size, trim, a.colors, a.dry_run)
        to += b0; tn += b1
        print("%-5s%-34s%13s%13s%16s" % (tag, d.name,
              "%dx%d" % (w0, h0), "%dx%d" % (w1, h1),
              kb(b0) + " -> " + kb(b1)))

    pct = 100 - tn * 100 // max(1, to)
    print("\ntotal: %s -> %s  (-%d%%), files: %d" % (kb(to), kb(tn), pct, len(jobs)))

    for dead in ("covers", "fonts"):
        p = root / dead
        if p.is_dir():
            sz = sum(f.stat().st_size for f in p.rglob("*") if f.is_file())
            print("[!] " + dead + "/ = " + kb(sz) + " - never read by code, can drop from romfs")

    print("\nDRY-RUN: nothing written." if a.dry_run else "\nNext: make")

if __name__ == "__main__":
    main()
