# test_phase0.py
#
# Phase 0: Grundlegende CAN-Verbindung & Motoransteuerung
#
# Ablauf:
#   1. CAN verbinden
#   2. mks.enable(bus, 0x01)
#   3. mks.read_encoder(bus, 0x01) → ausgeben
#   4. mks.move_absolute(bus, 0x01, 16384) → Motor dreht eine Umdrehung
#   5. 3 Sekunden warten
#   6. mks.read_encoder(bus, 0x01) → ausgeben
#   7. Differenz ausgeben
#   8. mks.move_absolute(bus, 0x01, 0) → zurück zu 0
#   9. 3 Sekunden warten
#  10. mks.disable(bus, 0x01)
#  11. Bus trennen
#
# Parameter:
#   MOVE_SPEED  = 1000
#   MOVE_ACCEL  = 20
#   CAN_CHANNEL = "COM3"
#
# Logging auf INFO.

import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import logging
import time

from src.can_bus import CanBus
from src import mks_driver as mks

# ── Parameter ────────────────────────────────────────────────────
MOVE_SPEED = 1000
MOVE_ACCEL = 20
CAN_CHANNEL = "COM3"
CAN_BITRATE = 500000


def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )
    logger = logging.getLogger("test_phase0")
    logger.info("=== Test Phase 0 gestartet ===")

    # ── 1. CAN verbinden ──────────────────────────────────────────
    bus = CanBus(channel=CAN_CHANNEL, bitrate=CAN_BITRATE)

    try:
        logger.info("Verbinde CAN-Bus (Channel=%s) ...", CAN_CHANNEL)
        if not bus.connect():
            logger.error("Verbindung fehlgeschlagen")
            return
        logger.info("CAN-Bus verbunden")

        # ── 2. Enable ─────────────────────────────────────────────
        logger.info("Enable ID=0x01 ...")
        if not mks.enable(bus, 0x01):
            logger.error("Enable fehlgeschlagen")
            return
        logger.info("Enable erfolgreich")
        time.sleep(0.5)

        # ── 3. Encoder-Position vor der Bewegung ──────────────────
        enc_before = mks.read_encoder(bus, 0x01)
        if enc_before is None:
            logger.error("Encoder lesen vor Bewegung fehlgeschlagen")
            return
        logger.info("Encoder-Position vor Bewegung: %d", enc_before)

        # ── 4. Move absolute (16384 = eine Umdrehung) ─────────────
        logger.info("Bewege zu Position 16384 (eine Umdrehung) ...")
        if not mks.move_absolute(bus, 0x01, 16384, speed=MOVE_SPEED, accel=MOVE_ACCEL):
            logger.error("Move absolute fehlgeschlagen")
            return
        logger.info("Move absolute gesendet")

        # ── 5. Warten ─────────────────────────────────────────────
        logger.info("Warte 3 Sekunden ...")
        time.sleep(3)

        # ── 6. Encoder-Position nach der Bewegung ─────────────────
        enc_after = mks.read_encoder(bus, 0x01)
        if enc_after is None:
            logger.error("Encoder lesen nach Bewegung fehlgeschlagen")
            return
        logger.info("Encoder-Position nach Bewegung: %d", enc_after)

        # ── 7. Differenz ausgeben ─────────────────────────────────
        diff = enc_after - enc_before
        logger.info("Differenz (nach - vor): %d Schritte", diff)

        # ── 8. Zurück zu 0 ────────────────────────────────────────
        logger.info("Bewege zurück zu Position 0 ...")
        if not mks.move_absolute(bus, 0x01, 0, speed=MOVE_SPEED, accel=MOVE_ACCEL):
            logger.error("Move absolute zurück fehlgeschlagen")
            return
        logger.info("Move absolute zurück gesendet")

        # ── 9. Warten ─────────────────────────────────────────────
        logger.info("Warte 3 Sekunden ...")
        time.sleep(3)

        # ── 10. Disable ───────────────────────────────────────────
        logger.info("Disable ID=0x01 ...")
        if not mks.disable(bus, 0x01):
            logger.error("Disable fehlgeschlagen")
            return
        logger.info("Disable erfolgreich")

    except Exception:
        logger.exception("Unerwarteter Fehler")
    finally:
        # ── 11. Bus trennen ───────────────────────────────────────
        logger.info("Trenne CAN-Bus ...")
        bus.disconnect()
        logger.info("=== Test Phase 0 beendet ===")


if __name__ == "__main__":
    main()