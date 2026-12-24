# test_move_absolute.py
#
# Prüft die Kodierung von move_absolute (0xF5) ohne Hardware: Treiber und
# simulierter Motor hängen an einem virtuellen CAN-Bus von python-can.
#
# Aufruf (im Ordner arctos_robot):
#   python -m unittest tests.test_move_absolute

import logging
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import can

from src import mks_driver as mks
from src.can_bus import CanBus

CAN_ID = 0x01


class MoveAbsoluteTest(unittest.TestCase):
    def setUp(self) -> None:
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)

        self.bus = CanBus()
        self.bus.bus = can.Bus(interface="virtual", channel=self.id())
        self.addCleanup(self.bus.disconnect)

        self.motor = can.Bus(interface="virtual", channel=self.id())
        self.addCleanup(self.motor.shutdown)

    def move(self, position: int, status: int = 0x01, **kwargs):
        """Ruft move_absolute auf; gibt (Ergebnis, gesendetes Frame) zurück."""
        # Die Motorantwort liegt schon bereit, bevor der Treiber sie liest.
        reply = bytes([0xF5, status])
        reply += bytes([(CAN_ID + sum(reply)) & 0xFF])
        self.motor.send(
            can.Message(arbitration_id=CAN_ID, data=reply, is_extended_id=False)
        )
        ok = mks.move_absolute(self.bus, CAN_ID, position, **kwargs)
        msg = self.motor.recv(timeout=0)
        if msg is not None:
            self.assertEqual(msg.arbitration_id, CAN_ID)
        return ok, None if msg is None else bytes(msg.data)

    def test_beispiele_aus_dem_handbuch(self) -> None:
        # Abschnitt zu 0xF5: 600 RPM, acc 2, Ziel +0x4000 bzw. -0x4000
        for position, expected in (
            (0x4000, "f502580200400092"),
            (-0x4000, "f5025802ffc00011"),
        ):
            with self.subTest(position=position):
                ok, frame = self.move(position, speed=600, accel=2)
                self.assertTrue(ok)
                self.assertEqual(frame.hex(), expected)

    def test_position_mit_vorzeichen(self) -> None:
        for position, expected in (
            (0, "000000"),
            (1, "000001"),
            (-1, "ffffff"),
            (8_388_607, "7fffff"),
            (-8_388_607, "800001"),
        ):
            with self.subTest(position=position):
                ok, frame = self.move(position)
                self.assertTrue(ok)
                self.assertEqual(frame[4:7].hex(), expected)

    def test_tempo_und_beschleunigung(self) -> None:
        for speed, accel, expected in (
            (1, 0, "000100"),
            (1000, 20, "03e814"),
            (3000, 255, "0bb8ff"),
        ):
            with self.subTest(speed=speed, accel=accel):
                ok, frame = self.move(0, speed=speed, accel=accel)
                self.assertTrue(ok)
                self.assertEqual(frame[1:4].hex(), expected)

    def test_standardwerte_bleiben_bei_1000_rpm_und_acc_20(self) -> None:
        _, frame = self.move(16384)
        self.assertEqual(frame[1:4].hex(), "03e814")

    def test_ungueltige_werte_werden_nicht_gesendet(self) -> None:
        for position, kwargs in (
            (8_388_608, {}),
            (-8_388_608, {}),
            (0, {"speed": 0}),  # wäre laut Handbuch ein Stopp-Befehl
            (0, {"speed": -1}),
            (0, {"speed": 3001}),
            (0, {"accel": -1}),
            (0, {"accel": 256}),
        ):
            with self.subTest(position=position, **kwargs):
                ok, frame = self.move(position, **kwargs)
                self.assertFalse(ok)
                self.assertIsNone(frame)

    def test_run_fail_ergibt_false(self) -> None:
        ok, frame = self.move(-16384, status=0x00)
        self.assertFalse(ok)
        self.assertIsNotNone(frame)


if __name__ == "__main__":
    unittest.main()
