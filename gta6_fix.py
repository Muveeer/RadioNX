#!/usr/bin/env python3
# gta6_fix.py — кладёт иконки VI ровно туда, где их ищет код
import os, re, shutil
from PIL import Image
try: import sys; sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception: pass

SRC = r"D:\Stol\GTA5"
DST = r"C:\dev\RadioSphereNX\romfs\gta\stations"
PRJ = r"C:\dev\RadioSphereNX"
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
RULES = [
 ("emoji1572765874627280937","worldwide-fm"), ("emoji1566122355946950746","symphony-fm"),
 ("emoji1572764263343194122","honey-fm"), ("emoji1572764885589164122","gloriana-blues-radio"),
 ("emoji1572766318393036952","circoloco-records-radio"),
 ("ab67706c0000da84a05493483b7f","stockyard-fm"), ("ab67706c0000da84b3112ea9f90c","radio-on-u"),
 ("ab67706c0000da8480491c902d58","emotion-98-3"), ("gsu92bbxf9uh1","the-chamber-106-6"),
 ("zqa8yubxf9uh1","cocoteo-fm"), ("musicpreviewsite","back-country-radio"),
 ("flashlogo","flash-fm"), ("afrobank","afrobank-fm"), ("vicecityfm","vice-city-fm"),
 ("vrock","v-rock"), ("thewipe","the-wipe"), ("wktt","wktt"), ("vcrr","vcrr"),
 ("laola","radio-la-ola"), ("ljr","leonida-jazz-radio"), ("kaleidoscope","kaleidoscope-fm"),
 ("dirtysouth","dirty-south-classics"), ("thrillbilly","thrillbilly-mud-club-radio"),
 ("vault","the-vault-radio"), ("honey","honey-fm"), ("gloriana","gloriana-blues-radio"),
 ("symphony","symphony-fm"), ("stockyard","stockyard-fm"), ("worldwide","worldwide-fm"),
 ("circoloco","circoloco-records-radio"), ("cocoteo","cocoteo-fm"), ("emotion","emotion-98-3"),
 ("leonidajazz","leonida-jazz-radio"), ("onu","radio-on-u"),
]
valid = {s for s, _ in STATIONS}
picked = {}

# 1) исходники из D:\Stol\GTA5
if os.path.isdir(SRC):
    for f in sorted(os.listdir(SRC)):
        if not f.lower().endswith((".png",".webp",".jpg",".jpeg")): continue
        n = norm(os.path.splitext(f)[0])
        for key, slug in RULES:
            if key in n and slug not in picked:
                picked[slug] = os.path.join(SRC, f); break
# 2) stray-файлы прошлого запуска где-то в дереве проекта
for root, dirs, files in os.walk(PRJ):
    if os.path.abspath(root) == os.path.abspath(DST): continue
    for f in files:
        if not f.lower().endswith(".png"): continue
        slug = f[2:-4] if f.startswith("6_") else (f[:-4] if os.path.basename(root) == "6" else None)
        if slug in valid and slug not in picked:
            picked[slug] = os.path.join(root, f)
# 3) нечёткий добор по названию
for slug, name in STATIONS:
    if slug in picked or not os.path.isdir(SRC): continue
    k1, k2 = norm(slug), norm(name)
    for f in sorted(os.listdir(SRC)):
        n = norm(os.path.splitext(f)[0])
        if (len(k1) >= 4 and (k1 in n or n in k1)) or (len(k2) >= 4 and (k2 in n or n in k2)):
            picked[slug] = os.path.join(SRC, f); break

os.makedirs(os.path.join(DST, "6"), exist_ok=True)
ok, miss = [], []
for slug, name in STATIONS:
    if slug not in picked:
        miss.append(slug); print("[MISS]", slug); continue
    im = Image.open(picked[slug]).convert("RGBA")
    bbox = im.getchannel("A").point(lambda v: 255 if v > 10 else 0).getbbox()
    if bbox: im = im.crop(bbox)
    im.thumbnail((SIZE, SIZE), LANCZOS)
    im.save(os.path.join(DST, "6", slug + ".png"), optimize=True)
    im.save(os.path.join(DST, "6_" + slug + ".png"), optimize=True)
    ok.append(slug); print("[ OK ]", slug, "<-", picked[slug])
print(f"\nГотово {len(ok)}/24. Нет: {', '.join(miss) or '—'}")
print("Проверка:", len([f for f in os.listdir(DST) if f.startswith('6_')]), "плоских файлов в", DST)