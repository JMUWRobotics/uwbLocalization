# Robot-Sim

## Projektidee

Dieses Projekt simuliert die Lokalisierung mit UWB-Messungen und vergleicht verschiedene Algorithmen zur Positionsschätzung von Ankern/Tag im 2D-Raum. Die Ergebnisse werden grafisch dargestellt, sodass sich Verhalten und Unterschiede der Verfahren direkt beobachten lassen.

## Projekt starten

Das Projekt wird mit `uv` ausgeführt:

```bash
uv run main.py
```

## Was kann man konfigurieren?

### `robot_sim/models.py`

- `DISTANCE_STD_DEV`: Standardabweichung des Messrauschens für Distanzmessungen.
- `WHEEL_DISTANCE`: Abstand zwischen linkem und rechtem Rad (wichtig für die Kinematik beim Drehen/Fahren).

### `robot_sim/view_control.py`

- `UPDATE_PATH_INTERVAL`: Intervall (ms), in dem Pfad-/Update-Signale periodisch gesendet werden.
- `UPDATE_INTERVAL`: Tick-Intervall (ms) für die Fahrbewegung.
- `SPEED`: Standard-Geschwindigkeit in m/s für die Steuerung.

## Architekturüberblick

- In `robot_sim/providers/` sind die verschiedenen Algorithmen implementiert.
- Die Provider reagieren auf Signale aus `robot_sim/events.py`.
- In `robot_sim/app.py` wird festgelegt, welche Algorithmen instanziiert und damit ausgeführt werden.
