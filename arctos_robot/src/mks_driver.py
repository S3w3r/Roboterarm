# mks_driver.py
# Ansteuerung des MKS SERVO42D über CAN (slcan, Windows).
#
# Nutzt die CanBus-Klasse aus can_bus.py für die rohe CAN-Kommunikation.
#
# Befehlstabelle (MKS SERVO42D):
#   0xF3 – Enable  (data[1]=0x01) / Disable (data[1]=0x00)
#   0xF5 – Absolute Position (8 Bytes, siehe move_absolute)
#   0xF7 – Emergency Stop
#   0x31 – Encoder-Position lesen (fortlaufend, int48)
#
# CAN-Frame Format (generell):
#   Byte0:     Befehlscode
#   Byte1..n:  Parameter
#   Letztes Byte: CRC = Summe(alle vorherigen Bytes) & 0xFF
#
# Antwortformat:
#   - Gleicher Befehlscode wie gesendet (NICHT cmd | 0x80)
#   - Nutzdaten folgen
#   - Letztes Byte: CRC

import logging
import struct
from typing import Optional

from src.can_bus import CanBus

logger = logging.getLogger(__name__)

# ── Befehlscodes ─────────────────────────────────────────────────
CMD_ENABLE          = 0xF3
CMD_MOVE_ABSOLUTE   = 0xF5
CMD_EMERGENCY_STOP  = 0xF7
CMD_READ_ENCODER    = 0x31


def _crc(can_id: int, data: bytes) -> int:
    """Berechnet MKS-CRC: (can_id + Summe aller Datenbytes) & 0xFF."""
    return (can_id + sum(data)) & 0xFF


def _build_frame(can_id: int, cmd: int, params: bytes = b"") -> bytes:
    """Baut ein CAN-Frame inkl. CRC-Byte am Ende (immer 8 Bytes).

    Aufbau: [cmd] [params...] [7-params_len Nullen] [crc]
    """
    payload = bytes([cmd]) + params
    # Auf genau 7 Payload-Bytes auffüllen
    payload = payload.ljust(7, b'\x00')
    crc = _crc(can_id, payload)
    return payload + bytes([crc])


def _expect_response(
    bus: CanBus,
    expected_cmd: int,
    can_id: int,
    min_len: int = 2,
    timeout: float = 1.0,
) -> Optional[bytes]:
    """Liest eine CAN-Antwort und prüft Befehlscode + CRC + CAN-ID.

    Liest in einer Schleife (max. 10 Versuche, je 0.1s recv-Timeout),
    verwirft alte/ungültige Nachrichten und gibt erst bei einer
    passenden Antwort zurück. Bei Erreichen der Gesamtlaufzeit
    (max(timeout, 10 * 0.1s)) wird None zurückgegeben.

    Wichtig: MKS antwortet mit dem *gleichen* Befehlscode
    (nicht cmd | 0x80).

    Args:
        bus: CanBus-Instanz.
        expected_cmd: Erwarteter Befehlscode.
        can_id: CAN-ID des Geräts.
        min_len: Minimale Anzahl Bytes in der Antwort (inkl. CRC).
        timeout: Gesamte Wartezeit in Sekunden.

    Returns:
        Rohdaten der Antwort (ohne CRC) bei Erfolg, None bei Fehler/Timeout.
    """
    import time as _time

    max_attempts = 10
    recv_timeout = 0.1
    deadline = _time.monotonic() + max(timeout, max_attempts * recv_timeout)

    for attempt in range(max_attempts):
        remaining = deadline - _time.monotonic()
        if remaining <= 0:
            break

        msg = bus.receive_message(timeout=min(recv_timeout, remaining))
        if msg is None:
            continue  # Timeout innerhalb recv – nächster Versuch

        # -- CAN-ID prüfen --
        if msg.arbitration_id != can_id:
            logger.debug(
                "Antwort von anderer ID (0x%02X statt 0x%02X) – verworfen (Versuch %d)",
                msg.arbitration_id,
                can_id,
                attempt + 1,
            )
            continue

        data = msg.data

        # -- Mindestlänge prüfen --
        if len(data) < min_len:
            logger.debug(
                "Antwort zu kurz (%d Bytes, erwartet >=%d): ID=0x%02X – verworfen (Versuch %d)",
                len(data),
                min_len,
                can_id,
                attempt + 1,
            )
            continue

        # -- Befehlscode prüfen (MKS antwortet mit gleichem Code) --
        if data[0] != expected_cmd:
            logger.debug(
                "Unerwarteter Antwort-Code von ID=0x%02X: "
                "empfangen=0x%02X, erwartet=0x%02X – verworfen (Versuch %d)",
                can_id,
                data[0],
                expected_cmd,
                attempt + 1,
            )
            continue

        # -- CRC prüfen --
        received_crc = data[-1]
        calculated_crc = _crc(can_id, data[:-1])
        if received_crc != calculated_crc:
            logger.warning(
                "CRC-Fehler in Antwort von ID=0x%02X: "
                "empfangen=0x%02X, berechnet=0x%02X (Versuch %d)",
                can_id,
                received_crc,
                calculated_crc,
                attempt + 1,
            )
            continue

        # -- Alles ok: Daten ohne CRC zurückgeben --
        return data[:-1]

    logger.warning(
        "Keine gültige Antwort von ID=0x%02X (cmd=0x%02X) nach %d Versuchen",
        can_id,
        expected_cmd,
        max_attempts,
    )
    return None


# ── Öffentliche API ──────────────────────────────────────────────


def enable(bus: CanBus, can_id: int, timeout: float = 1.0) -> bool:
    """Aktiviert den Treiber einer Achse (0xF3).

    Frame: [0xF3, 0x01, 0, 0, 0, 0, 0, CRC]

    Args:
        bus: CanBus-Instanz.
        can_id: CAN-ID (z. B. 0x01 … 0x07).
        timeout: Wartezeit auf Antwort in Sekunden.

    Returns:
        True bei Erfolg, False bei Fehler.
    """
    frame = _build_frame(can_id, CMD_ENABLE, bytes([0x01]))
    logger.info("Enable ID=0x%02X", can_id)

    if not bus.send_message(can_id, frame):
        return False

    resp = _expect_response(bus, CMD_ENABLE, can_id, min_len=2, timeout=timeout)
    if resp is None:
        return False

    logger.debug("Enable bestätigt für ID=0x%02X", can_id)
    return True


def disable(bus: CanBus, can_id: int, timeout: float = 1.0) -> bool:
    """Deaktiviert den Treiber einer Achse (0xF3).

    Frame: [0xF3, 0x00, 0, 0, 0, 0, 0, CRC]

    Args:
        bus: CanBus-Instanz.
        can_id: CAN-ID (z. B. 0x01 … 0x07).
        timeout: Wartezeit auf Antwort in Sekunden.

    Returns:
        True bei Erfolg, False bei Fehler.
    """
    frame = _build_frame(can_id, CMD_ENABLE, bytes([0x00]))
    logger.info("Disable ID=0x%02X", can_id)

    if not bus.send_message(can_id, frame):
        return False

    resp = _expect_response(bus, CMD_ENABLE, can_id, min_len=2, timeout=timeout)
    if resp is None:
        return False

    logger.debug("Disable bestätigt für ID=0x%02X", can_id)
    return True


def move_absolute(
    bus: CanBus,
    can_id: int,
    position: int,
    speed: int = 2000,
    accel: int = 100,
    timeout: float = 2.0,
) -> bool:
    """Setzt die Absolutposition einer Achse (0xF5).

    Frame (exakt 8 Bytes):
      Byte0: 0xF5
      Byte1: 0x03 (speed high, fest)
      Byte2: 0xE8 (speed low, fest = 1000 RPM)
      Byte3: 0x14 (accel, fest = 20)
      Byte4-6: position als 3 Bytes (steps24, Big-Endian)
      Byte7: CRC (wird von _build_frame automatisch berechnet)

    Die Richtung wird durch das Vorzeichen von `position` bestimmt:
      position >= 0 → CCW (Vorwärts)
      position < 0  → CW (Rückwärts)
    Der absolute Wert von `position` wird für den Befehl verwendet.

    Antwort-Status (resp[1]):
      0x00 = run fail  → return False
      0x01 = starting  → ok
      0x02 = complete  → ok

    Args:
        bus: CanBus-Instanz.
        can_id: CAN-ID.
        position: Zielposition in Encoder-Schritten.
                  Vorzeichen bestimmt Richtung.
        speed: Ignoriert (Referenz nutzt feste Werte 0x03, 0xE8).
        accel: Ignoriert (Referenz nutzt festen Wert 0x14).
        timeout: Wartezeit auf Antwort in Sekunden.

    Returns:
        True bei Erfolg, False bei Fehler.
    """
    # Byte1-3: feste Werte aus Referenz
    byte1 = 0x03
    byte2 = 0xE8
    byte3 = 0x14

    # Byte4-6: steps24
    abs_pos = min(abs(position), 8_388_607)
    pos_bytes = struct.pack(">I", abs_pos)[1:]  # nur untere 3 Bytes

    params = bytes([byte1, byte2, byte3]) + pos_bytes
    frame = _build_frame(can_id, CMD_MOVE_ABSOLUTE, params)

    logger.info(
        "Absolutposition ID=0x%02X: pos=%d, dir=%s",
        can_id,
        abs_pos,
        "CW" if position < 0 else "CCW",
    )

    if not bus.send_message(can_id, frame):
        return False

    resp = _expect_response(bus, CMD_MOVE_ABSOLUTE, can_id, min_len=3, timeout=timeout)
    if resp is None:
        return False

    # Antwort-Status prüfen
    status = resp[1] if len(resp) > 1 else 0x00
    if status == 0x00:
        logger.error(
            "Absolutposition fehlgeschlagen (run fail) für ID=0x%02X", can_id
        )
        return False
    elif status == 0x01:
        logger.debug("Absolutposition gestartet für ID=0x%02X", can_id)
    elif status == 0x02:
        logger.debug("Absolutposition abgeschlossen für ID=0x%02X", can_id)
    else:
        logger.warning(
            "Absolutposition unbekannter Status 0x%02X für ID=0x%02X",
            status,
            can_id,
        )

    return True


def emergency_stop(bus: CanBus, can_id: int, timeout: float = 1.0) -> bool:
    """Sofortstopp einer Achse (0xF7).

    Frame: [0xF7, 0, 0, 0, 0, 0, 0, CRC]
    Antwort: [0xF7, 0, 0, 0, 0, 0, 0, CRC] → Status in resp[1]

    Args:
        bus: CanBus-Instanz.
        can_id: CAN-ID.
        timeout: Wartezeit auf Antwort in Sekunden.

    Returns:
        True bei Erfolg, False bei Fehler.
    """
    frame = _build_frame(can_id, CMD_EMERGENCY_STOP)
    logger.warning("Emergency Stop ID=0x%02X", can_id)

    if not bus.send_message(can_id, frame):
        return False

    # Antwort: mindestens [cmd][status][crc] = 3 Bytes
    resp = _expect_response(bus, CMD_EMERGENCY_STOP, can_id, min_len=3, timeout=timeout)
    if resp is None:
        return False

    status = resp[1] if len(resp) > 1 else -1
    logger.debug("Emergency Stop bestätigt für ID=0x%02X (status=0x%02X)", can_id, status)
    return True


def read_encoder(bus: CanBus, can_id: int, timeout: float = 1.0) -> Optional[int]:
    """Liest die fortlaufende Encoder-Position einer Achse (0x31).

    Frame:   [0x31, 0, 0, 0, 0, 0, 0, CRC]
    Antwort: [0x31, Position als int48 (6 Bytes, Big-Endian), CRC]

    Eine Umdrehung ändert den Wert um 0x4000 (16384), je nach Drehrichtung
    nach oben oder unten. Welche Richtung positiv zählt, beschreibt das
    Handbuch (V1.0.3) widersprüchlich; das ist am Motor zu prüfen.
    0xF5 (move_absolute) verwendet dieselbe Skala als Zielposition.

    Nicht 0x30 verwenden: Dieser Befehl liefert Umdrehungszähler (int32)
    und Winkel (uint16, 0–0x3FFF) getrennt, also keinen fortlaufenden Wert.

    Returns:
        Position als int (Encoder-Schritte), oder None bei Fehler.
    """
    frame = _build_frame(can_id, CMD_READ_ENCODER)
    logger.debug("Lese Encoder ID=0x%02X", can_id)

    if not bus.send_message(can_id, frame):
        return None

    # Antwort: 8 Bytes, Position in Byte1-6
    resp = _expect_response(bus, CMD_READ_ENCODER, can_id, min_len=8, timeout=timeout)
    if resp is None:
        return None

    position = int.from_bytes(resp[1:7], "big", signed=True)

    logger.debug("Encoder ID=0x%02X: %d Schritte", can_id, position)
    return position


def emergency_stop_all(bus: CanBus, can_ids: list[int], timeout: float = 0.5) -> bool:
    """Sendet Emergency Stop an mehrere Achsen.

    Args:
        bus: CanBus-Instanz.
        can_ids: Liste der CAN-IDs (z. B. [0x01, 0x02, …]).
        timeout: Timeout pro Achse in Sekunden.

    Returns:
        True wenn alle erfolgreich, sonst False.
    """
    success = True
    for cid in can_ids:
        if not emergency_stop(bus, cid, timeout):
            success = False
    return success


def enable_all(bus: CanBus, can_ids: list[int], timeout: float = 0.5) -> bool:
    """Aktiviert mehrere Achsen."""
    success = True
    for cid in can_ids:
        if not enable(bus, cid, timeout):
            success = False
    return success


def disable_all(bus: CanBus, can_ids: list[int], timeout: float = 0.5) -> bool:
    """Deaktiviert mehrere Achsen."""
    success = True
    for cid in can_ids:
        if not disable(bus, cid, timeout):
            success = False
    return success
