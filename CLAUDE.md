# LuminaGrowX – Hinweise für Claude Code

Projektüberblick, Architektur und UI-Regeln: @GEMINI.md

Antworten, Code-Kommentare und UI-Texte auf Deutsch.

## Einrichtung auf einem neuen Rechner (ohne VS Code)
1. Git, Python 3 und für Releases die GitHub CLI (`gh auth login`) installieren.
2. PlatformIO Core über das offizielle Installationsskript einrichten:
   `curl -fsSL -o get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py` und `python get-platformio.py`.
   Es legt `pio` unter `~/.platformio/penv/Scripts/pio.exe` (Windows) bzw. `~/.platformio/penv/bin/pio` ab. `tools/make_factory_bin.ps1` erwartet genau diesen Windows-Pfad.
3. `pio run` lädt Plattform, Toolchain und Bibliotheken beim ersten Mal selbst. Weitere lokale Dateien sind nicht nötig (`include/secrets.h` wird nicht mehr verwendet).

## Befehle
| Zweck | Befehl |
|---|---|
| Firmware bauen | `pio run` |
| Dateisystem-Image bauen (gzip über `tools/pio_web_gzip.py`) | `pio run -t buildfs` |
| Flashen per USB – immer beides | `pio run -t upload` und `pio run -t uploadfs` |
| Serieller Monitor | `pio device monitor` |
| OTA-Paket `release/LuminaGrowX_Update.tar` | `make_update.bat` |
| GitHub-Release veröffentlichen | `publish_release.bat` (nur auf ausdrücklichen Wunsch) |

`uploadfs` überschreibt das gesamte Dateisystem inklusive der Logs auf der Box. Um Logs zu behalten, das OTA-Paket über `/update` hochladen.

Es gibt keine automatischen Tests. Nach Änderungen mindestens `pio run` und bei UI-Änderungen `pio run -t buildfs` ausführen und die Seiten im Browser prüfen.

## Arbeiten mit Git
- An diesem Repo wird von mehreren Rechnern gearbeitet: vor Änderungen `git fetch` und den Stand mit `origin/main` vergleichen.
- **Das Repo ist öffentlich.** Keine Schlüssel, Passwörter oder persönlichen Daten committen – und keine Schlüssel in die Firmware einkompilieren, denn `firmware.bin` liegt in den Releases.
- Version steht in `include/version.h`, die Release-Notizen kommen aus dem passenden Abschnitt in `CHANGELOG.md`.

## Vorgaben für die VPD-/Lüfter-Regelung (`lib/plant_ctrl`)
Kleine Box (~160 l) mit passivem Einlass und hoher Totzeit. Abluft kann den VPD nur erhöhen, nie aktiv senken.
- **Lüfter aus ist ein gültiger Regelzustand.** Schon minimale Dauerabluft kann die Box übertrocknen; „Lüfter immer minimal laufen lassen“ ist keine Lösung.
- Unnötiges Ein/Aus-Takten vermeiden: Jeder Start erzeugt durch den Kickstart einen Luftpuls und damit eine VPD-Spitze.
- Beide Abluftlüfter teilen sich die Last (leiser als einer mit hoher Drehzahl). Beim Zuschalten des zweiten darf kein Luftsprung entstehen.
- Der führende Lüfter wechselt einmal pro Kalendertag, gespeichert in NVS.
- Der Vernebler spielt in der Basisregelung keine Rolle (nicht jede Box hat einen).
- Der I-Anteil wird absichtlich nur alle 60 s bewertet und im Totband gehalten, nicht abgebaut. Das Totband liegt asymmetrisch oberhalb des Solls. Beides behebt ein Sägezahn-Schwingen; nicht ohne Messdaten ändern.
- In der Wachstumsphase begrenzt der RH-Cap von 65 % den VPD zusätzlich (Humidity-Priority). Das ist so gewollt.
- Bei Regelproblemen zuerst prüfen, ob Lüfterschwankungen mit echten VPD-/RH-Schwankungen zusammenfallen oder nur vom Regler selbst kommen.

## Vorgaben für die Trocknung
- Mindestdrehzahl der Abluft 5 % wie im Grow.
- Kein automatischer Stopp: Die Box hält die Bedingungen und meldet, dass die Ernte fertig ist. Maßgeblich ist der tägliche Feuchte-Check (ERH ≤ 62 %), nicht die Tageszahl.
- Der Umluft-Lüfter ist nur mit LC-Filter-Addon regelbar, sonst nur An/Aus (`applyCircFan_`).
