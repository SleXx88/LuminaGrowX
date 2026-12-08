# OTA-Updates (TAR-Pakete)

Ab Version V0.5 unterstützt die Web-UI Updates über ein TAR-Paket:

- Firmware-Update (optional): Datei `firmware.bin` im Paket wird als Sketch geflasht.
- Web-Assets-Update: Alle Dateien unter `www/` im Paket werden selektiv nach LittleFS kopiert (z. B. `www/index.html` -> `/index.html`).
  `tools/make_tar.ps1` legt HTML/CSS/JS/MD gzip-komprimiert ab (`www/index.html.gz`); beim Entpacken wird die jeweils andere Variante (`/index.html` bzw. `/index.html.gz`) entfernt, damit nie eine veraltete Datei ausgeliefert wird.
- Konfiguration unter `/cfg` bleibt unberührt.

TAR-Paket erstellen (Beispiel):

```bash
# im Release-Ordner, z. B. build/
# optional: firmware.bin ablegen
mkdir -p www
cp path/to/index.html www/
cp path/to/custom.css www/
tar -cvf package-V0.6.tar firmware.bin www/
```

## Online-Update (GitHub-Release)

Die Box fragt nach dem Start und danach alle 6 Stunden das neueste Release von `SleXx88/LuminaGrowX` ab und lädt bei einem Update die Datei `LuminaGrowX_Update.tar` direkt aus dem Release.

- Das Repository ist öffentlich, ein Zugangsschlüssel ist nicht nötig. GitHub erlaubt ohne Anmeldung 60 API-Abfragen pro Stunde und IP-Adresse.
- Angeboten werden nur Versionen, die neuer als die laufende Firmware sind (`Vx.y.z`).
- Veröffentlicht wird mit `publish_release.bat`.

Alternative, falls GitHub nicht erreichbar ist: ein Manifest auf einem eigenen Server:

```json
{
  "version": "V0.6",
  "tar_url": "https://<host>/path/to/package-V0.6.tar"
}
```

Die Manifest-URL wird per `POST /api/update/config` (`manifest_url`) gesetzt und im NVS gespeichert.

## Web-UI

- `/update` zeigt die aktuelle Version, prüft auf neue Releases, startet das Online-Update und erlaubt das manuelle Hochladen einer `.tar` Datei.
- Die Suche läuft auf der Box im Hintergrund: `POST /api/update/check` startet sie, `GET /api/update/check` liefert `running` und danach das Ergebnis.
- Die Regelung läuft während Download und Installation weiter.
- Bei einem Firmware-Update startet das Gerät automatisch neu. Werden nur Web-Dateien aktualisiert, ist kein Neustart nötig.

