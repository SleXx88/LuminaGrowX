# PlatformIO Pre-Script: Web-Assets für das LittleFS-Image gzip-komprimieren.
#
# Die Quelldateien bleiben unverändert und editierbar in data/. Nur beim Bauen
# bzw. Hochladen des Dateisystems (buildfs / uploadfs) wird ein Staging-Ordner
# .pio/build/<env>/fsdata erzeugt, in dem .html/.css/.js/.md/.svg als <datei>.gz
# liegen. Alle anderen Dateien (z.B. grow_ablauf.json, das die Firmware selbst
# liest) werden unverändert kopiert.
#
# Der Webserver (ESPAsyncWebServer >= 3.x) liefert <datei>.gz automatisch mit
# Content-Encoding: gzip und ETag aus -> ca. 75 % weniger Übertragung, und
# unveränderte Dateien beantwortet er per 304 ohne erneuten Download.

Import("env")  # noqa: F821  (von SCons bereitgestellt)

import gzip
import os
import shutil

from SCons.Script import COMMAND_LINE_TARGETS  # noqa: E402

GZ_EXT = (".html", ".css", ".js", ".md", ".svg")
FS_TARGETS = ("buildfs", "uploadfs", "uploadfsota")


def _prepare_fs_data():
    src = env.subst("$PROJECT_DATA_DIR")  # noqa: F821
    dst = os.path.join(env.subst("$BUILD_DIR"), "fsdata")  # noqa: F821
    if not os.path.isdir(src):
        print("[web_gzip] Kein data/-Ordner gefunden – übersprungen")
        return

    shutil.rmtree(dst, ignore_errors=True)
    os.makedirs(dst, exist_ok=True)
    raw_total = 0
    out_total = 0
    # Versionshinweise immer aus dem Projektordner: data/CHANGELOG.md ist nur eine nicht
    # eingecheckte Kopie, die veraltet sein oder (frischer Klon) fehlen kann.
    changelog = os.path.join(env.subst("$PROJECT_DIR"), "CHANGELOG.md")  # noqa: F821
    has_changelog = os.path.isfile(changelog)
    for root, _dirs, files in os.walk(src):
        rel_root = os.path.relpath(root, src)
        out_root = os.path.join(dst, rel_root) if rel_root != "." else dst
        os.makedirs(out_root, exist_ok=True)
        if rel_root == "." and has_changelog and "CHANGELOG.md" not in files:
            files.append("CHANGELOG.md")
        for name in files:
            s = os.path.join(root, name)
            if rel_root == "." and has_changelog and name == "CHANGELOG.md":
                s = changelog
            raw = os.path.getsize(s)
            raw_total += raw
            if name.lower().endswith(GZ_EXT):
                d = os.path.join(out_root, name + ".gz")
                with open(s, "rb") as fi, open(d, "wb") as fo:
                    # mtime=0 -> reproduzierbare Images
                    with gzip.GzipFile(filename="", mode="wb", fileobj=fo, compresslevel=9, mtime=0) as gz:
                        shutil.copyfileobj(fi, gz)
            else:
                d = os.path.join(out_root, name)
                shutil.copy2(s, d)
            out_total += os.path.getsize(d)

    env.Replace(PROJECT_DATA_DIR=dst)  # noqa: F821
    print("[web_gzip] FS-Daten: %d KB -> %d KB (%s)" % (raw_total // 1024, out_total // 1024, dst))


if any(t in COMMAND_LINE_TARGETS for t in FS_TARGETS):
    _prepare_fs_data()
