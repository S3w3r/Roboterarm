# mks_driver.py
# Ansteuerung des MKS SERVO42D über CAN.
# Implementiert:
#   - Absolutposition (0xF5):           Setzt Soll-Position in Schritten
#   - Homing (0x91):                    Referenzfahrt
#   - Enable / Disable (0xF3):          Treiber aktivieren/deaktivieren
#   - Emergency Stop (0xF7):            Sofortstopp
#   - Heartbeat-Überwachung:            Empfängt periodische Status-Telegramme
#   - Encoder-Werte:                    16384 counts/rev, Subdivisions 16
