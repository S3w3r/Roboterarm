# test_read_encoder.py
#
# Prüft mks_driver.read_encoder gegen einen simulierten Motor am virtuellen
# CAN-Bus von python-can. Es wird keine Hardware angesprochen.
#
# Aufruf (im Ordner arctos_robot):
#   pip install python-can pytest
#   python -m pytest tests/test_read_encoder.py

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import can
import pytest

from src import mks_driver as mks
from src.can_bus import CanBus

CAN_ID = 0x01


def with_crc(can_id: int, payload: bytes) -> bytes:
    return payload + bytes([(can_id + sum(payload)) & 0xFF])


class SimulatedMotor(can.Listener):
    """Beantwortet 0x30 und 0x31 so, wie es das MKS-Handbuch beschreibt."""

    def __init__(self, bus: can.BusABC, position: int = 0):
        self.bus = bus
        self.position = position
        self.requests: list[bytes] = []
        self.override: list[tuple[int, bytes]] | None = None

    def on_message_received(self, msg: can.Message) -> None:
        self.requests.append(bytes(msg.data))
        for can_id, data in self.replies(msg):
            self.bus.send(
                can.Message(arbitration_id=can_id, data=data, is_extended_id=False)
            )

    def replies(self, msg: can.Message) -> list[tuple[int, bytes]]:
        if self.override is not None:
            return self.override
        cmd = msg.data[0]
        if cmd == 0x31:
            value = self.position.to_bytes(6, "big", signed=True)
        elif cmd == 0x30:
            carry, angle = divmod(self.position, 0x4000)
            value = carry.to_bytes(4, "big", signed=True) + angle.to_bytes(2, "big")
        else:
            return []
        return [(CAN_ID, with_crc(CAN_ID, bytes([cmd]) + value))]


@pytest.fixture
def setup(request):
    channel = request.node.name
    host = CanBus()
    host.bus = can.Bus(interface="virtual", channel=channel)
    motor_bus = can.Bus(interface="virtual", channel=channel)
    motor = SimulatedMotor(motor_bus)
    notifier = can.Notifier(motor_bus, [motor], timeout=0.05)
    yield host, motor
    notifier.stop()
    motor_bus.shutdown()
    host.disconnect()


@pytest.mark.parametrize(
    "position",
    [
        0,
        1,
        -1,
        0x3FFF,
        0x4000,  # eine Umdrehung vorwärts
        -0x4000,  # eine Umdrehung rückwärts
        5 * 0x4000 + 123,
        -5 * 0x4000 - 123,
        2**31,  # passt nicht mehr in int32
        -(2**31) - 1,
        2**47 - 1,
        -(2**47),
    ],
)
def test_reads_position(setup, position):
    host, motor = setup
    motor.position = position
    assert mks.read_encoder(host, CAN_ID) == position


@pytest.mark.parametrize(
    "frame, expected",
    [
        ("31 00 00 00 00 40 00 72", 0x4000),
        ("31 FF FF FF FF C0 00 EE", -0x4000),
    ],
)
def test_decodes_fixed_frames(setup, frame, expected):
    host, motor = setup
    motor.override = [(CAN_ID, bytes.fromhex(frame))]
    assert mks.read_encoder(host, CAN_ID) == expected


def test_sends_command_0x31(setup):
    host, motor = setup
    mks.read_encoder(host, CAN_ID)
    assert motor.requests == [bytes.fromhex("31 00 00 00 00 00 00 32")]


def test_skips_unrelated_frames(setup):
    host, motor = setup
    motor.override = [
        (0x02, with_crc(0x02, bytes.fromhex("31 00 00 00 00 00 07"))),  # andere Achse
        (CAN_ID, with_crc(CAN_ID, bytes.fromhex("30 00 00 00 01 29 EF"))),  # alter Befehl
        (CAN_ID, bytes.fromhex("31 00 00 00 00 00 07 00")),  # falsche CRC
        (CAN_ID, with_crc(CAN_ID, bytes.fromhex("31 FF FF FF FF FF FE"))),
    ]
    assert mks.read_encoder(host, CAN_ID) == -2


def test_returns_none_without_reply(setup):
    host, motor = setup
    motor.override = []
    assert mks.read_encoder(host, CAN_ID, timeout=0.2) is None
