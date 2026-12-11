# Updates

Firmware und Weboberfläche werden zusammen als ein Paket ausgeliefert: `LuminaGrowX_Update.tar`. Einstellungen, Grow-Stand und Logs bleiben beim Update erhalten.

## Online-Update

Die Box fragt nach dem Start und danach alle 6 Stunden bei GitHub nach dem neuesten Release. Gibt es eine neuere Version, zeigt sie das in der Weboberfläche unter *Update* und in Home Assistant an. Ein Klick lädt das Paket direkt aus dem Release und installiert es.

- Angeboten werden nur Versionen, die neuer sind als die laufende (`Vx.y.z`).
- Das Repository ist öffentlich, ein Zugangsschlüssel ist nicht nötig. GitHub erlaubt ohne Anmeldung 60 Abfragen pro Stunde und IP-Adresse.
- Die Regelung läuft während Download und Installation weiter.
- Nach einem Firmware-Update startet die Box neu. Enthält das Paket nur Web-Dateien, ist kein Neustart nötig.

Statt GitHub kann die Box auch ein Manifest auf einem eigenen Server abfragen. Die Adresse wird per `POST /api/update/config` (`manifest_url`) gesetzt:

```json
{
  "version": "V1.4.0",
  "tar_url": "https://<server>/LuminaGrowX_Update.tar"
}
```

## Update von Hand

Unter *Update* lässt sich eine `.tar`-Datei auch direkt hochladen. Das ist der Weg für Boxen ohne Internet oder zum Testen eines eigenen Builds.

## Aufbau des Pakets

```
firmware.bin        neue Firmware (optional)
www/index.html.gz   Weboberfläche, gzip-komprimiert
www/app.js.gz
www/...
```

- `firmware.bin` wird in den freien der beiden Firmware-Bereiche geschrieben. Erst wenn das vollständig geklappt hat, startet die Box von dort.
- Alles unter `www/` wird ins Dateisystem kopiert, `www/index.html.gz` landet als `/index.html.gz`. Liegt danach eine alte unkomprimierte Fassung derselben Datei daneben, löscht die Box sie, damit nie eine veraltete Seite ausgeliefert wird.
- Konfiguration und Logs werden nicht angefasst.

`tools/make_tar.ps1` (oder `make_update.bat`) baut das Paket aus der aktuellen Firmware und dem Ordner `data/`.

## Factory-Image

`LuminaGrowX_Factory.bin` enthält Bootloader, Partitionstabelle, Firmware und das Dateisystem mit der Weboberfläche in einer Datei. Es ist für neue oder defekte Boxen gedacht und wird per USB geflasht, zum Beispiel mit dem [Adafruit WebSerial ESPTool](https://adafruit.github.io/Adafruit_WebSerial_ESPTool/) an Adresse 0x0.

Das Factory-Image löscht alle Einstellungen und Logs. Für eine Box im Betrieb immer das Update-Paket nehmen.

## Release veröffentlichen

1. Version in `include/version.h` erhöhen und oben in `CHANGELOG.md` einen Abschnitt `## [Vx.y.z] - JJJJ-MM-TT` anlegen. Die Box zeigt diesen Text als Update-Hinweis an.
2. Update-Paket bauen und auf einer Box testen.
3. Committen und pushen.
4. `publish_release.bat` ausführen. Das Skript baut Update-Paket und Factory-Image und legt mit der GitHub CLI das Release an. Der Tag entsteht auf dem Stand von `origin/main`.
