# Arctos 6-DOF Roboterarm

Steuerungssoftware für einen 6-DOF Roboterarm auf Basis von:
- Raspberry Pi 3A+
- CANable v2 (SocketCAN)
- 6× MKS SERVO42D (CAN-Bus, 500 kbit/s)

## Ordnerstruktur

| Pfad | Beschreibung |
|------|-------------|
| `src/` | Hauptquellcode (Python-Module) |
| `config/` | Geräte- und Kalibrierungskonfiguration (JSON/YAML) |
| `poses/` | Aufgezeichnete Posen (JSON) für Teach & Repeat |
| `scripts/` | Hilfsskripte (z. B. Not-Aus, Bewegungstests) |
| `tests/` | Unit- und Integrationstests |
| `logs/` | Laufzeitlogs |
