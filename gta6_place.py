#!/usr/bin/env python3
# Раскладывает логотипы GTA VI: D:\Stol\GTA5 -> romfs\gta\stations\6
import os, re, sys, io, urllib.request
from PIL import Image, ImageDraw, ImageFont

try: sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception: pass

SRC          = r"D:\Stol\GTA5"
STATIONS_OUT = r"C:\dev\RadioSphereNX\romfs\gta\stations"
GAMES_OUT    = r"C:\dev\RadioSphereNX\romfs\gta\games"
SIZE = 256
LANCZOS = getattr(Image, "Resampling", Image).LANCZOS
norm = lambda s: re.sub(r"[^a-z0-9]+", "", s.lower())

STATIONS = [
 ("afrobank-fm","AfroBank FM"), ("back-country-radio","Back Country Radio"),
 ("circoloco-records-radio","CircoLoco Records Radio"), ("cocoteo-fm","Cocoteo FM"),
 ("dirty-south-classics","Dirty South Classics"), ("emotion-98-3","Emotion 98.3"),
 ("flash-fm","Flash FM"), ("gloriana-blues-radio","Gloriana Blues Radio"),
 ("honey-fm","Honey FM"), ("kaleidoscope-fm","Kaleidoscope FM"),
 ("leonida-jazz-radio","Leonida Jazz Radio"), ("radio-la-ola","Radio La Ola"),
 ("radio-on-u","Radio On-U"), ("stockyard-fm","Stockyard FM"),
 ("symphony-fm","Symphony FM"), ("the-chamber-106-6","The Chamber 106.6"),
 ("the-vault-radio","The Vault Radio"), ("the-wipe","The Wipe"),
 ("thrillbilly-mud-club-radio","Thrillbilly Mud Club Radio"), ("v-rock","V-Rock"),
 ("vcrr","VCRR"), ("vice-city-fm","Vice City FM"), ("wktt","WKTT"),
 ("worldwide-fm","Worldwide FM"),
]

# подстрока в нормализованном имени файла -> slug (специфичные хэши — первыми)
RULES = [
 ("emoji1572765874627280937","worldwide-fm"),
 ("emoji1566122355946950746","symphony-fm"),
 ("emoji1572764263343194122","honey-fm"),
 ("emoji1572764885589164122","gloriana-blues-radio"),
 ("emoji1572766318393036952","circoloco-records-radio"),
 ("ab67706c0000da84a05493483b7f","stockyard-fm"),
 ("ab67706c0000da84b3112ea9f90c","radio-on-u"),
 ("ab67706c0000da8480491c902d58","emotion-98-3"),
 ("gsu92bbxf9uh1","the-chamber-106-6"),
 ("zqa8yubxf9uh1","cocoteo-fm"),
 ("musicpreviewsite","back-country-radio"),
 ("flashlogo","flash-fm"), ("afrobank","afrobank-fm"),
 ("vicecityfm","vice-city-fm"), ("vrock","v-rock"), ("thewipe","the-wipe"),
 ("wktt","wktt"), ("vcrr","vcrr"), ("laola","radio-la-ola"),
 ("ljr","leonida-jazz-radio"), ("kaleidoscope","kaleidoscope-fm"),
 ("dirtysouth","dirty-south-classics"), ("thrillbilly","thrillbilly-mud-club-radio"),
 ("vault","the-vault-radio"), ("honey","honey-fm"), ("gloriana","gloriana-blues-radio"),
 ("symphony","symphony-fm"), ("stockyard","stockyard-fm"), ("worldwide","worldwide-fm"),
 ("circoloco","circoloco-records-radio"), ("cocoteo","cocoteo-fm"),
 ("emotion","emotion-98-3"), ("leonidajazz","leonida-jazz-radio"), ("onu","radio-on-u"),
]

def process(im, size):
    im = im.convert("RGBA")
    bbox = im.getchannel("A").point(lambda v: 255 if v > 10 else 0).getbbox()
    if bbox: im = im.crop(bbox)          # обрезка прозрачных полей, как gtaTrimAlpha
    im.thumbnail((size, size), LANCZOS)  # вписываем в 256x256, как для GTA 5/4
    return im

def save_station(slug, im):
    d = os.path.join(STATIONS_OUT, "6"); os.makedirs(d, exist_ok=True)
    im.save(os.path.join(d, slug + ".png"), optimize=True)                      # stations\6\slug.png
    im.save(os.path.join(STATIONS_OUT, "6_" + slug + ".png"), optimize=True)    # stations\6_slug.png

def placeholder(name):
    im = Image.new("RGBA", (SIZE, SIZE), (0, 0, 0, 0))
    d = ImageDraw.Draw(im); font = None
    for f in ("impact.ttf", "arialbd.ttf", "segoeuib.ttf", "arial.ttf"):
        try:
            font = ImageFont.truetype(os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts", f), 52)
            break
        except Exception: continue
    if font is None: font = ImageFont.load_default()
    lines, cur = [], ""
    for w in name.upper().split():
        t = (cur + " " + w).strip()
        if d.textlength(t, font=font) <= SIZE - 20 or not cur: cur = t
        else: lines.append(cur); cur = w
    if cur: lines.append(cur)
    lh = getattr(font, "size", 20) + 8
    y = (SIZE - lh * len(lines)) // 2
    for ln in lines:
        d.text(((SIZE - d.textlength(ln, font=font)) // 2, y), ln, font=font, fill=(235, 238, 245, 255))
        y += lh
    return im

def main():
    if not os.path.isdir(SRC):
        print("Нет папки:", SRC); return
    files = [f for f in sorted(os.listdir(SRC))
             if f.lower().endswith((".png", ".webp", ".jpg", ".jpeg"))]
    picked = {}
    for f in files:
        n = norm(os.path.splitext(f)[0])
        for key, slug in RULES:
            if key in n and slug not in picked:
                picked[slug] = f; break
    for slug, name in STATIONS:            # запасной нечёткий поиск по названию
        if slug in picked: continue
        k1, k2 = norm(slug), norm(name)
        for f in files:
            n = norm(os.path.splitext(f)[0])
            if (len(k1) >= 4 and (k1 in n or n in k1)) or (len(k2) >= 4 and (k2 in n or n in k2)):
                picked[slug] = f; break
    ok, plch = [], []
    for slug, name in STATIONS:
        dst = os.path.join(STATIONS_OUT, "6", slug + ".png")
        if slug in picked:
            im = Image.open(os.path.join(SRC, picked[slug])); im.load()
            save_station(slug, process(im, SIZE))
            ok.append(slug); print(f"[ OK ] {slug:28s} <- {picked[slug]}")
        elif os.path.exists(dst):
            ok.append(slug); print(f"[KEEP] {slug:28s} (уже есть)")
        else:
            save_station(slug, placeholder(name))
            plch.append(slug); print(f"[PLCH] {slug:28s} (текстовая заглушка)")
    try:                                   # логотип/обложка игры для полки
        req = urllib.request.Request("https://www.gtavice.net/content/images/gta6-logo.png",
                                     headers={"User-Agent": "Mozilla/5.0"})
        im = Image.open(io.BytesIO(urllib.request.urlopen(req, timeout=25).read())); im.load()
        os.makedirs(GAMES_OUT, exist_ok=True)
        process(im, 256).save(os.path.join(GAMES_OUT, "6_logo.png"), optimize=True)
        process(im, 384).save(os.path.join(GAMES_OUT, "6.png"), optimize=True)
        print("[ OK ] games\\6_logo.png + games\\6.png")
    except Exception as e:
        print("games/6: не скачалось (", e, ") — положи 6_logo.png и 6.png вручную")
    print(f"\nГотово: {len(ok)}/{len(STATIONS)} настоящих, заглушки: {', '.join(plch) or '—'}")
    if plch:
        print("Кинь настоящие png в D:\\Stol\\GTA5 и запусти ещё раз — заглушки заменятся.")

if __name__ == "__main__":
    main()