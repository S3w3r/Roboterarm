# joint.py
# Repräsentiert eine einzelne Achse (Joint).
# Attribute:
#   - can_id (int):            CAN-ID (z. B. 0x01 … 0x07)
#   - name (str):              Bezeichnung (Joint1 … Joint6)
#   - calibration_offset      Kalibrierungs-Offset in Schritten
#   - direction (int):         Richtung (+1 / -1)
#   - gear_ratio (float):      Getriebeübersetzung (z. B. 13.5, 150 …)
#   - home_offset             Offset nach Referenzpunkt
#   - current_position (int):  Aktuelle Absolutposition in Encoder-Schritten
