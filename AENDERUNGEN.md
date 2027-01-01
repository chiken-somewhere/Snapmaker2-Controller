# Snapmaker 2.0 Controller 5.2.52: Verbesserungen für die normale Maschine

Für A150, A250 und A350 ohne zweiten Dualextruder. Grundlage ist die Originalfirmware 5.2.1
(Snapmaker2-Controller, Commit `314c167b0a1ce331d867b10abd32e00908e4aa9c`).
Verfahrwege, Leveling und Y-Richtung sind wie im Original.

**Stand: kompiliert und am Rechner geprüft, noch auf keiner Maschine getestet.**

## Neue und geänderte Funktionen

| Funktion | Original | Jetzt |
|---|---|---|
| Filamentsensor | nach jedem Start wieder an | je Düse dauerhaft abschaltbar: `M412 T0 S0`, `M500`. Das Display meldet dann "geladen" |
| `M600` | braucht den aktiven Sensor | geht auch bei abgeschaltetem Sensor |
| Düse hochgedrückt (Dualextruder) | nur Meldung im Terminal | Druck pausiert, abschaltbar: `M3101 P0` |
| Bett wird nicht warm | heizt endlos weiter | Bett aus und Druck gestoppt nach 5 Minuten: `M3101 B<Minuten>`, `B0` = nie |
| Live-Z | -0,5 bis +2 mm, nur am Display | Grenze einstellbar bis -5 mm (`M3101 Z-5`), Wert je Düse mit `M218 T0 L-0.6` |
| Workspaces | `G54`/`G55`, für alle Köpfe gemeinsam | `G54` bis `G59`, getrennt für 3DP, Dualextruder, Laser und CNC |
| `M206` | Laser und CNC teilen sich Werte mit 3DP | eigener Wert für 3DP, Dualextruder, CNC und jeden Lasertyp (1,6 W, 10 W, 20 W, 40 W, 2 W IR) |
| `G54` bis `G59` nach `G28` | Nullpunkt falsch angewendet | richtig angewendet |
| `G92` | überschreibt auch nicht genannte Achsen im Workspace | ändert nur die genannten |
| `M428` | nur bis zum Neustart | mit `M500` speicherbar |
| Position zum Kopftausch | fest in der Display-App | einstellbar und speicherbar mit `M3102` |
| `M104 S0` ohne `T` | nur die aktive Düse aus | alle Düsen aus |
| `M218` | zeigt nur Offsets | zeigt alle Offsets und Live-Z |
| `M503` | | listet zusätzlich Workspaces, `M206` der Laser, `M412`, `M3101` und Live-Z |
| Bauteillüfter (Dualextruder) | links und rechts gekoppelt | `M106 P0`/`P1` einzeln, nur mit dem Modul-Patch |

`M3101` ohne Zusatz zeigt die Einstellungen. Dauerhaft wird alles mit `M500`.

## Pause bei hochgedrückter Düse

- Löst nur im laufenden Druck aus, wenn die Düse mindestens eine halbe Sekunde weggedrückt ist. Nicht beim Werkzeugwechsel.
- Die Original-App zeigt nur den pausierten Druck, ohne Grund. Die App aus dem Fork `chiken-somewhere/Snapmaker-SM2-Screen-App`
  zeigt den Dialog "Nozzle Lifted". Im Terminal steht immer: `nozzle was pushed up, print paused: T..`
- Fortsetzen wird abgelehnt, solange die Düse noch oben hängt. Klemmt der Sensor selbst: `M3101 P0`.

## Bett-Schutzabschaltung

- Überwacht wird nur, solange das Bett mehr als 10 °C unter dem Ziel liegt. Es muss dann alle 5 Minuten mindestens 2 °C wärmer werden.
- Langsames Aufheizen löst sie nicht aus. Bleibt ein Bett dauerhaft weit unter dem Ziel stehen, die Zeit erhöhen.

## Live-Z

- Das Menü am Display geht weiterhin nur bis -0,5 mm. Tiefere Werte nur per `M218 T.. L..`.
- Unterhalb von -0,5 mm schützt nichts mehr vor einer Fahrt ins Bett. In kleinen Schritten herantasten.

## Position zum Kopftausch

Die Stelle, an die die Maschine zum Tauschen des Kopfs von Hand fährt.

| Befehl | Wirkung |
|---|---|
| `M3102` | zeigt die Position |
| `M3102 S` | übernimmt die aktuelle Position |
| `M3102 X160 Y335 Z200` | setzt sie direkt, einzelne Achsen gehen auch |
| `M3102 P` | fährt hin |
| `M3102 R` | zurück zum Standard (Mitte X, Y ganz am Rand, halbe Höhe) |
| `M500` | speichert dauerhaft |

- Vorher `G28`. Muss Z nach oben, fährt es zuerst. Nach unten geht es erst, wenn X und Y am Ziel sind.
- Die Werte sind Maschinenkoordinaten (`G53`) der linken Düse. Alle Köpfe und Düsen halten an derselben mechanischen Stelle.
- X und Y fahren auf gerader Linie. Docks oder hohe Teile auf dem Weg erkennt die Firmware nicht.
- Im Druck darf der G-Code `M3102 P` nutzen. Bei laufendem Laser oder CNC und in einer Pause wird es abgelehnt.
- Der vorhandene Punkt "Park for Easy Swap" am Display rechnet seine Position selbst aus und nutzt diese hier **nicht**.
  Dafür muss die App `M3102 P` senden.

## Bauen

```
git clone https://github.com/Snapmaker/Snapmaker2-Controller
cd Snapmaker2-Controller
git checkout 314c167b0a1ce331d867b10abd32e00908e4aa9c
git apply ../controller.patch
pio run
pio run -t pack
```

- Schon 5.2.51 eingespielt? Dann nur `git apply ../controller-update-5.2.52.patch`.
- Beim Update werden Einstellungen und Bettraster der Originalfirmware übernommen. Einmal `M500` senden.
- **Zurück zur Originalfirmware:** Einstellungen und Bettraster gehen verloren, danach neu leveln.

## Modul-Patch (optional)

`module-optional.patch` gehört zu Snapmaker2-Modules, Commit `a2fefd5c127ecf9e4158c594ab6ff1e874c32a07`, und ergibt v1.13.20:

- Bauteillüfter links und rechts getrennt, ohne Mindestdrehzahl (Original: mindestens 60 %)
- Düsenheizungen aus, wenn der Controller 10 Sekunden schweigt

Ohne ihn funktioniert alles andere genauso. Das Modul-Paket geht an **alle** angesteckten Module. Köpfe mit neuerer
Firmware (z. B. v1.14.6) kommen damit auf einen älteren Stand. Der 2-W-IR-Laser darf nicht damit geflasht werden,
der veröffentlichte Quellcode kennt ihn nicht. Vorher `M218` notieren.
