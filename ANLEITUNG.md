# Tischtest: zweiter Dualextruder am Snapmaker 2.0

**Stand 5.2.121 (Controller) und 1.13.20 (Modul).** An der Maschine bestätigt sind Homing, Heizen, Werkzeugwechsel
und Offsets bis 5.2.115. Die Pause bei hochgedrückter Düse löst bei T3 aus (vor 5.2.120, noch mit falschem Dialog). Alles andere ab 5.2.118 ist nur kompiliert und am Rechner geprüft.

## Neu in 5.2.118

| Befehl | Wirkung |
|---|---|
| `M3101` | zeigt die drei folgenden Einstellungen, dauerhaft mit `M500` |
| `M3101 P0` / `P1` | Pause aus/an, wenn eine Düse hochgedrückt wird (T0 bis T3). Standard: an |
| `M3101 B5` | Bett aus, wenn es 5 Minuten nicht wärmer wird. `B0` = nie. Standard: 5 |
| `M3101 Z-5` | tiefster erlaubter Live-Z-Wert. Standard: -5 |
| `M218 T2 L-0.6` | Live-Z einer Düse setzen (T0 bis T3), dauerhaft mit `M500` |
| `M106 P0` / `P1` / `P2` / `P3` | Bauteillüfter einzeln: A links, A rechts, B links, B rechts. Ohne `P` beide Lüfter des gewählten Kopfs |
| `M206` | getrennt für jeden Lasertyp, `M503` zeigt alle |

- **Pause:** Ab 5.2.120 meldet der Controller sie als Düsenfehler statt als Filamentende. Die eigene App zeigt dann "Nozzle Lifted",
  die Original-App nur den pausierten Druck. Im Terminal steht `nozzle was pushed up, print paused: T..`. Fortsetzen geht erst, wenn die Düse wieder unten ist.
- **Neustart nach Not-Aus (5.2.121):** `M1999` geht jetzt auch im Not-Aus-Zustand. Ist der Knopf noch gedrückt, sperrt die Maschine nach dem Neustart wieder.
- **Bett:** Überwacht wird nur, solange das Bett mehr als 10 °C unter dem Ziel liegt. Es muss dann in 5 Minuten 2 °C wärmer werden.
- **Live-Z:** Das Display geht nur bis -0,5 mm. Steht der Wert tiefer, bewirkt der erste Druck auf "tiefer" nichts, danach wirken die Tasten wieder schrittweise.
- **Lüfter einzeln und ohne Mindestdrehzahl** nur mit Modul-Firmware 1.13.20. Ältere Köpfe bleiben gekoppelt.
- `M3100` heizt im Test jetzt bis 285 °C, weiterhin höchstens 10 Minuten ohne neuen Befehl.

**Update von 5.2.117:** `git apply ../controller-update-5.2.118.patch`, danach der Reihe nach 5.2.119, 5.2.120 und 5.2.121. Für das Modul von 1.13.19 `git apply ../module-update-1.13.20.patch`.

**Reihenfolge:** 1. Controller. 2. Kopf B allein angesteckt, dann testen. 3. Kopf A erst, wenn B läuft, ebenfalls allein.
Vorher `M218` von Kopf A notieren, der Wechsel von 1.14.6 kann gespeicherte Werte verändern. Den 2-W-IR-Laser nie mit diesem
Modul-Paket flashen, der veröffentlichte Quellcode kennt ihn nicht.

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

## Was die Patches ändern

**controller.patch** (Snapmaker2-Controller, Commit `314c167b0a1ce331d867b10abd32e00908e4aa9c`)
- Ein zweiter Dualkopf wird als "Kopf B" angemeldet. T0/T1 und das Display bleiben bei Kopf A.
- Kopf B wird am Toolhead-Port (Split) oder am Add-on-Port automatisch erkannt.
- Ein einzelner Kopf ist immer Kopf A, auch am Add-on-Port. Die Motorsignale gehen automatisch dorthin.
- Bei zwei Köpfen ist Kopf A der am Toolhead-Port. Beim Split ist es der mit der kleineren CAN-Kennung.
- Z-Verfahrweg 358 statt 334 mm, Untergrenze für Bettraster-Werte 1 statt 35 mm (nur für die umgebaute Maschine).
- Neuer Befehl `M3100` (siehe unten), Version 5.2.121.
- Heizung Kopf B: höchstens 285 °C, im Test mit `M3100` Abschaltung nach 10 Minuten ohne neuen Befehl.
- Bei einem Heizfehler an Kopf B gehen alle Heizungen aus, auch Kopf A und Bett.
- Bei Übertemperatur an Kopf B wird zusätzlich die 24-V-Versorgung seines Ports abgeschaltet (Neustart nötig).

**module.patch** (Snapmaker2-Modules, Commit `a2fefd5c127ecf9e4158c594ab6ff1e874c32a07`)
- Neuer Zustand "beide Extrudermotoren aus".
- Heizung aus, wenn der Controller 10 Sekunden nicht erreichbar ist. Der Originalcode des Dualkopfs prüft das nicht.
- Ein Dateiname wurde korrigiert, damit der Code auch unter Linux baut. Version 1.13.20.

## Bauen

```
git clone https://github.com/Snapmaker/Snapmaker2-Modules
cd Snapmaker2-Modules
git checkout a2fefd5c127ecf9e4158c594ab6ff1e874c32a07
git apply ../module.patch
pio run
pio run -t pack
cd ..

git clone https://github.com/Snapmaker/Snapmaker2-Controller
cd Snapmaker2-Controller
git checkout 314c167b0a1ce331d867b10abd32e00908e4aa9c
git apply ../controller.patch
pio run
pio run -t pack
```

Wer schon 5.2.117 oder neuer hat, nimmt nur die Update-Patches (siehe oben).

Die fertigen USB-Dateien heißen `Snapmaker_V..._Datum.bin` und liegen jeweils im Ordner `release`.

## Aufspielen

1. Original-Firmware von Snapmaker auf einem zweiten USB-Stick bereithalten.
2. **Achtung:** Köpfe können ab Werk eine neuere Modul-Firmware haben (hier v1.14.6) als der öffentliche Quellcode
   (v1.13.x). Das Modul-Paket setzt sie auf den älteren Stand. Den Original-Kopf daher abstecken, solange er nicht bewusst umgerüstet wird.
2. Zuerst das Modul-Paket einspielen. Es geht an **alle** beim Einschalten angesteckten Module,
   auch an die Linearmodule. Eine Auswahl einzelner Module gibt es nicht.
   - **Kopf B an Add-on 1:** Nur Kopf B braucht das Update. Kopf A vorher stromlos abstecken und
     Kopf B allein an den Toolhead-Port stecken. Danach umstecken.
   - **Split-Kabel:** Beide Köpfe brauchen das Update, nacheinander einzeln angesteckt.
3. Danach das Controller-Paket einspielen.

## Anschluss

- Nur stromlos stecken.
- **Variante 1 (bevorzugt): Kopf A am Toolhead-Port, Kopf B an Add-on 1.** Kein Split nötig.
  `M3100` muss bei Kopf A `port 1` und bei Kopf B `port 2` zeigen. `M1029` ist nicht nötig.
  Der gepatchte Kopf (Kennung 13636300, `DUAL_B_HEAD_ID`) gehört an Add-on 1, der andere an den Toolhead-Port.
- **Variante 2: Split am Toolhead-Port.** 24 V, GND, CAN-H, CAN-L, STEP, DIR und ENABLE parallel.
- Vor dem ersten Anstecken an Add-on 1 Stecker und Belegung (24 V, GND) nachmessen.
- Die Strombelastbarkeit der Ports ist nicht dokumentiert. Beim ersten Test nur eine Düse heizen,
  Bett und Kopf A kalt lassen.
- CAN braucht an jedem Ende des Busses einen Abschluss. Stichleitung zu Kopf B kurz halten.

## Testablauf (USB-Konsole, 115200 Baud, kein Filament)

| Schritt | Befehl | Erwartung |
|---|---|---|
| 1 | `M3100` | Beide Köpfe mit verschiedener Kennung, Raumtemperatur an allen vier Düsen |
| 2 | `M3100 H0 S50` | Nur die linke Düse von Kopf B wird warm |
| 3 | `M3100 H0 S0`, dann `M3100 H1 S50` | Nur die rechte Düse von Kopf B wird warm |
| 4 | `M3100 H1 S0` | Beide Ziele 0, Düsen kühlen ab |
| 5 | `M302 P1`, `M83` | Kalte Extrusion erlaubt, relative Extrusion |
| 6 | `M3100 E0`, `G1 E5 F120` | Nur Motor A links dreht |
| 7 | dasselbe mit `E1`, `E2`, `E3` | Nur A rechts, B links, B rechts |
| 8 | `M3100 X`, `M302 P0` | Normalzustand, Kopf A wieder druckbereit |
| 9 | `M3100 H0 S50`, dann das CAN-Paar von Kopf B trennen (24 V bleibt dran) | Konsole meldet Fehler, Heizung geht nach etwa 10 s aus |

Schritt 9 ist der wichtigste. Erst wenn er klappt, höher als 50 °C heizen. Die Abschaltung
an der Düse nachmessen, die Konsole sieht den getrennten Kopf nicht mehr.

- `M3100 E2` und `E3` erst nach dem Heizbefehl senden, denn Heizen schaltet die Motoren von Kopf B ab.
- `M3100 R` löscht einen Fehler. Die Heizung bleibt dabei aus.
- Fehlercodes: 1 keine Messwerte, 2 Übertemperatur, 3 Fühlerfehler, 4 heizt nicht, 5 Temperatur fällt ab, 6 CAN-Senden fehlgeschlagen.
- Immer dabeibleiben und den Netzschalter in Reichweite haben.
- Vor jedem normalen Druck `M3100 X` senden oder die Maschine neu starten.

## T2 und T3 (ab 5.2.108)

T2 ist die linke, T3 die rechte Düse von Kopf B.

| Befehl | Wirkung |
|---|---|
| `G28` | Referenziert auch die Hebemechanik von Kopf B |
| `T2`, `T3` | Wählt Kopf B. Beim Wechsel zwischen den Köpfen gibt es **keine X/Y-Bewegung**, das Docken macht der Slicer-G-Code |
| `M104`/`M109 T2 S..` | Heizt Kopf B, höchstens 285 °C. Ohne `T` gilt das aktive Werkzeug |
| `M104 S0` | Ohne `T`: schaltet **alle vier Düsen** aus (Bett bleibt an). Mit `T` nur diese Düse. Im Slicer beim Werkzeugwechsel deshalb immer `T` angeben |
| `M106`/`M107` | Ohne Zusatz der Lüfter des gewählten Kopfs. Mit `T0`/`T1` immer Kopf A, mit `T2`/`T3` immer Kopf B. Mit `P0` bis `P3` einzeln (siehe oben) |
| `M218` | Zeigt die Offsets und Live-Z aller Düsen T0 bis T3 |
| `M218 T2 X.. Y.. Z..` | Feinkorrektur von T2 gegenüber T0. Mit `M500` dauerhaft speichern |
| `M218 T3 X.. Y.. Z..` | Versatz von T3, gemessen ab T0. Wird sofort dauerhaft in Kopf B gespeichert, `M500` ist nicht nötig |
| `M105` | Zeigt zusätzlich T2 und T3 |

- Seit 5.2.113: T2 = T0, solange kein eigener Wert gespeichert ist. T3 = T2 + der in Kopf B gespeicherte Versatz (`M3100`: `stored in head B`). T1 hat keinen Einfluss mehr.
- `M218 T3` gehört **nicht** mehr in den Start-G-Code, es überschreibt die Kalibrierung von Kopf B dauerhaft.
- `M218 T2` verschiebt T3 mit, deshalb zuerst T2, dann T3 setzen.
- `T2` <-> `T3` bewegt die Maschine wie T0 <-> T1: Z etwas hoch, etwa 26 mm in X.
- Beim Kopfwechsel geht der Bauteillüfter des alten Kopfs aus und der neue übernimmt die Drehzahl.
- Schlägt ein Werkzeugwechsel fehl oder meldet Kopf B einen Heizfehler, wird ein laufender Druck abgebrochen.

### Y-Richtung (5.2.117: wieder wie bis 5.2.114)

- Endschalter vorne = Y335, Y0 hinten. Leveling-Punkte in Y von 20 bis 320 mm.
- 5.2.115 und 5.2.116 hatten Y0 vorne. Einstellungen aus diesen Versionen rechnet 5.2.117 beim Start zurück: Y-Home-Offset auf Standard, Bettraster in Y gespiegelt, Y-Nullpunkte (G54 ff.) auf 0. Dauerhaft wird das mit `M500`.
- Y-Offsets der Düsen liegen in den Köpfen und müssen von Hand das Vorzeichen wechseln (`M218 T1 Y..`, `M218 T3 Y..`).
- Umschalten im Code: `Y_ENDSTOP_AT_FRONT` in `Marlin/Configuration.h`.
- Eine Firmware vor 5.2.115 setzt Einstellungen samt Bettraster auf Standard.

### Workspaces und Filamentsensor (ab 5.2.115)

- `G54` bis `G59` und `M206` gelten getrennt für 3DP, Dualextruder, Laser und CNC. `M206` mit `M500` speichern, `G92` speichert im gewählten Workspace sofort.
- `M412 T0 S0` schaltet den Filamentsensor einer Düse ab (T0 bis T3), `S1` wieder ein, `M412` zeigt alle. Mit `M500` speichern.

### Live-Z-Offset am Touchscreen (ab 5.2.112)

- Das vorhandene Menü im Druck wirkt auf den gewählten Kopf: links = T0 oder T2, rechts = T1 oder T3.
- Jede Düse hat ihren eigenen Wert. T2/T3 übernehmen den Wert von T0/T1, bis sie zum ersten Mal verstellt werden.
- Gespeichert wird beim Ende oder Abbruch des Drucks, wie bisher.
- Das Display liest den Wert nur beim Öffnen der Druckansicht. Nach einem Kopfwechsel kann dort die Zahl des anderen Kopfs stehen. Es wirkt immer nur die Änderung.
- `M3100` zeigt die Werte bei `live Z T2 ... T3`.

### Versatz T2 bestimmen (nur falls T2 nicht genau wie T0 sitzt)

Immer mit T0 als aktivem Werkzeug, erst Kopf A, dann Kopf B auf dem Schlitten:

1. Mit Düse T0 einen festen Punkt anfahren, `M114` notieren: X0 Y0 Z0
2. Kopf B aufnehmen, **T0 aktiv lassen**, denselben Punkt mit der linken Düse von Kopf B anfahren, `M114`: X1 Y1 Z1
3. `M218 T2 X(X0-X1) Y(Y0-Y1) Z(Z0-Z1)`

### Reihenfolge beim Kopfwechsel im Slicer

1. Z anheben, aktuellen Kopf im Dock ablegen, neuen Kopf aufnehmen
2. `T2` (oder `T0` usw.)
3. Weiterfahren. Ab hier gelten die Koordinaten des neuen Werkzeugs

### Einschränkungen

- Stromausfall während T2/T3: Der Druck lässt sich nicht fortsetzen, das wird abgelehnt.
- Pause und Abbruch fahren Z ganz hoch und X/Y an den Rand, auch mit Kopf B. Die Docks müssen dabei frei bleiben.
- Das Display zeigt nur T0/T1. Bei T2/T3 stimmt dort die Temperatur nicht.
- Flussrate und K-Faktor (`M900`) gelten je Seite: T2 nutzt die von T0, T3 die von T1.
