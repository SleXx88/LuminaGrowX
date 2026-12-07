# LuminaGrowX 🌱✨

LuminaGrowX ist eine modulare Software für den **ESP32-S3**, entwickelt als Herzstück eines vollautomatischen Grow-Systems – von der Anzucht bis zur Blüte.  
Das Projekt kombiniert moderne Sensorik, präzise Ansteuerung von Aktoren und eine flexible Architektur auf Basis eigener C++-Bibliotheken (`.h` / `.cpp`).  

Ziel ist ein System, das technisch leistungsfähig und dennoch einfach bedienbar ist – inspiriert vom klaren „Apple-like“ Design.

---

## 🛠️ Entwicklung

So wird ein neuer Windows-Rechner eingerichtet. VS Code ist nicht nötig.

**1. Programme installieren** (PowerShell, danach neu öffnen):

```powershell
winget install --id Git.Git -e
winget install --id GitHub.cli -e
winget install --id Python.Python.3.12 -e
irm https://claude.ai/install.ps1 | iex   # Claude Code
```

**2. PlatformIO installieren** und in den Suchpfad aufnehmen (danach PowerShell neu öffnen):

```powershell
irm https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py -OutFile "$env:TEMP\get-platformio.py"
python "$env:TEMP\get-platformio.py"
[Environment]::SetEnvironmentVariable('Path', [Environment]::GetEnvironmentVariable('Path','User') + ";$env:USERPROFILE\.platformio\penv\Scripts", 'User')
```

**3. Bei GitHub anmelden** (HTTPS, Anmeldung im Browser) und den Namen für Commits festlegen. Das Repository ist öffentlich, daher am besten die anonyme Adresse aus *GitHub › Settings › Emails* verwenden:

```powershell
gh auth login
git config --global user.name "Dein Name"
git config --global user.email "<anonyme GitHub-Adresse>"
```

**4. Projekt holen, bauen und Claude Code starten:**

```powershell
git clone https://github.com/SleXx88/LuminaGrowX.git
cd LuminaGrowX
pio run
claude
```

Der erste Build lädt Plattform und Bibliotheken herunter und dauert einige Minuten.

| Aufgabe | Befehl |
|---|---|
| Neuesten Stand holen | `git pull` |
| Update-Paket für die Box bauen | `make_update.bat` |
| Release veröffentlichen | `publish_release.bat` |

Projektwissen und Regeln für Änderungen stehen in [CLAUDE.md](CLAUDE.md), der Update-Ablauf in [docs/OTA.md](docs/OTA.md) und die Pinbelegung in [docs/GPIO_Belegung.md](docs/GPIO_Belegung.md).

---

## 📜 Lizenz & Nutzung

LuminaGrowX ist ab 2026 **kostenlose Software** (Freeware).  
Die Nutzung für private Zwecke ist ausdrücklich erlaubt. Eine kommerzielle Verwertung, Decompilierung oder die Verbreitung modifizierter Versionen ohne vorherige Zustimmung ist nicht gestattet.

Die verwendeten Bibliotheken (z. B. ESPAsyncWebServer, ArduinoJson) unterliegen ihren jeweiligen Open-Source-Lizenzen (MIT, LGPL, BSD). Details dazu finden sich in der Benutzeroberfläche unter „Info“.

---

## 🌍 Kontakt & Support

- **Projekt-Blog:** [MartinTeske-Blog.de](https://martinteske-blog.de)
- **Hardware:** [MutualGarden.de](https://mutualgarden.de)