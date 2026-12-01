#!/usr/bin/env python3
# gta6_icons.py — иконки станций GTA VI для RadioNX.  pip install pillow
# Запуск: python gta6_icons.py            (скачать всё, что можно)
#         python gta6_icons.py --local DIR (только переименовать/ужать свои файлы)
import io
import json
import os
import re
import sys
import time
import urllib.parse
import urllib.request
from PIL import Image

SIZE_STATION, SIZE_LOGO, SIZE_COVER = 256, 256, 384
OUT, MANUAL = "gta", "manual"
UA = {"User-Agent": "Mozilla/5.0 (RadioNX asset helper)"}

# slug, имя, страница GTA Wiki (None — пока нет), есть чистый PNG на gtavice.net
STATIONS = [
    ("afrobank-fm", "AfroBank FM", "AfroBank FM", False),
    ("back-country-radio", "Back Country Radio", "Back Country Radio", True),
    ("circoloco-records-radio", "CircoLoco Records Radio", None, False),
    ("cocoteo-fm", "Cocoteo FM", "Cocoteo FM", True),
    ("dirty-south-classics", "Dirty South Classics", "Dirty South Classics", True),
    ("emotion-98-3", "Emotion 98.3", "Emotion 98.3 (HD Universe)", False),
    ("flash-fm", "Flash FM", "Flash FM (HD Universe)", True),
    ("gloriana-blues-radio", "Gloriana Blues Radio", None, False),
    ("honey-fm", "Honey FM", None, False),
    ("kaleidoscope-fm", "Kaleidoscope FM", "Kaleidoscope FM (HD Universe)", False),
    ("leonida-jazz-radio", "Leonida Jazz Radio", None, False),
    ("radio-la-ola", "Radio La Ola", "Radio La Ola", False),
    ("radio-on-u", "Radio On-U", None, False),
    ("stockyard-fm", "Stockyard FM", None, False),
    ("symphony-fm", "Symphony FM", None, False),
    ("the-chamber-106-6", "The Chamber 106.6", "The Chamber 106.6", True),
    ("the-vault-radio", "The Vault Radio", None, False),
    ("the-wipe", "The Wipe", None, False),
    ("thrillbilly-mud-club-radio", "Thrillbilly Mud Club Radio", "Thrillbilly Mud Club", False),
    ("v-rock", "V-Rock", "V-Rock (HD Universe)", False),
    ("vcrr", "VCRR", None, False),
    ("vice-city-fm", "Vice City FM", "Vice City FM", False),
    ("wktt", "WKTT", "WKTT", False),
    ("worldwide-fm", "Worldwide FM", "Worldwide FM (GTA VI)", False),
]


def get(url, tries=3):
    for attempt in range(tries):
        try:
            req = urllib.request.Request(url, headers=UA)
            with urllib.request.urlopen(req, timeout=25) as response:
                return response.read()
        except Exception:
            if attempt == tries - 1:
                raise
            time.sleep(1 + attempt)


def open_img(data):
    try:
        im = Image.open(io.BytesIO(data))
        im.load()
        return im
    except Exception:
        return None  # gtavice может вернуть HTML с кодом 200 для отсутствующего файла


def from_gtavice(slug):
    url = f"https://www.gtavice.net/content/images/gta6-radio-station-{slug}-logo-transparent.png"
    try:
        return open_img(get(url)), url
    except Exception:
        return None, url


def fandom(params):
    return json.loads(get("https://gta.fandom.com/api.php?" + urllib.parse.urlencode(params)))


def from_wiki(title):
    data = fandom({"action": "query", "format": "json", "redirects": 1,
                   "prop": "pageimages", "piprop": "original", "titles": title})
    for page in data.get("query", {}).get("pages", {}).values():
        src = page.get("original", {}).get("source")
        if src:
            im = open_img(get(src))
            if im:
                return im, src
    return None, None


def from_wiki_search(name):
    data = fandom({"action": "query", "format": "json", "redirects": 1,
                   "generator": "search", "gsrsearch": name + " GTA VI",
                   "gsrlimit": 3, "gsrnamespace": 0,
                   "prop": "pageimages", "piprop": "original"})
    pages = sorted(data.get("query", {}).get("pages", {}).values(),
                   key=lambda page: page.get("index", 99))
    for page in pages:
        src = page.get("original", {}).get("source")
        if src:
            im = open_img(get(src))
            if im:
                return im, src
    return None, None


norm = lambda value: re.sub(r"[^a-z0-9]+", "", value.lower())


def from_manual(slug, name, folder):
    if not os.path.isdir(folder):
        return None, None
    keys = [key for key in (norm(slug), norm(name)) if len(key) >= 4]
    for filename in sorted(os.listdir(folder)):
        if not filename.lower().endswith((".png", ".webp", ".jpg", ".jpeg")):
            continue
        stem = norm(os.path.splitext(filename)[0])
        if any(key in stem or stem in key for key in keys):
            path = os.path.join(folder, filename)
            with open(path, "rb") as source:
                im = open_img(source.read())
            if im:
                return im, filename
    return None, None


def process(im, size):
    im = im.convert("RGBA")
    bbox = im.getchannel("A").point(lambda value: 255 if value > 10 else 0).getbbox()
    if bbox:
        im = im.crop(bbox)
    im.thumbnail((size, size), Image.LANCZOS)
    return im


def save_station(slug, im):
    directory = os.path.join(OUT, "stations", "6")
    os.makedirs(directory, exist_ok=True)
    im.save(os.path.join(directory, slug + ".png"), optimize=True)
    im.save(os.path.join(OUT, "stations", "6_" + slug + ".png"), optimize=True)


def main():
    local = "--local" in sys.argv
    folder = sys.argv[sys.argv.index("--local") + 1] if local else MANUAL
    ok, missing = [], []
    for slug, name, wiki, gtavice in STATIONS:
        im = src = None
        if not local:
            if gtavice:
                im, src = from_gtavice(slug)
                time.sleep(.3)
            if im is None and wiki:
                im, src = from_wiki(wiki)
                time.sleep(.3)
            if im is None:
                im, src = from_wiki_search(name)
                time.sleep(.3)
        if im is None:
            im, src = from_manual(slug, name, folder)
        if im is None:
            missing.append(slug)
            print(f"[MISS] {slug}")
            continue
        save_station(slug, process(im, SIZE_STATION))
        ok.append(slug)
        print(f"[ OK ] {slug} <- {src}")

    if not local:
        try:
            im = open_img(get("https://www.gtavice.net/content/images/gta6-logo.png"))
            if im:
                os.makedirs(os.path.join(OUT, "games"), exist_ok=True)
                process(im, SIZE_LOGO).save(os.path.join(OUT, "games", "6_logo.png"), optimize=True)
                process(im, SIZE_COVER).save(os.path.join(OUT, "games", "6.png"), optimize=True)
                print("[ OK ] games/6_logo.png + games/6.png")
        except Exception as exc:
            print("game logo:", exc)

    print(f"\nГотово: {len(ok)}/{len(STATIONS)}. Нет: {', '.join(missing) or '—'}")
    if missing:
        print(f"Скачай их вручную (официальный сайт Rockstar / Logopedia), положи в '{folder}/' "
              "с именем, содержащим название станции, и запусти ещё раз.")


if __name__ == "__main__":
    main()
