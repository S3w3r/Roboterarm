# mks_driver.py
# Ansteuerung des MKS SERVO42D über CAN (slcan, Windows).
#
# Nutzt die CanBus-Klasse aus can_bus.py für die rohe CAN-Kommunikation.
#
# Befehlstabelle (MKS SERVO42D):
#   0xF3 – Enable  (data[1]=0x01) / Disable (data[1]=0x00)
#   0xF5 – Absolute Position (8 Bytes, siehe move_absolute)
#   0xF7 – Emergency Stop
#   0x30 – Encoder-Position lesen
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
from typing import Optional

from src.can_bus import CanBus

logger = logging.getLogger(__name__)

# ── Befehlscodes ─────────────────────────────────────────────────
CMD_ENABLE          = 0xF3
CMD_MOVE_ABSOLUTE   = 0xF5
CMD_EMERGENCY_STOP  = 0xF7
CMD_READ_ENCODER    = 0x30

# ── Grenzwerte für 0xF5 (laut MKS-Handbuch) ──────────────────────
MAX_POSITION = 8_388_607  # int24, symmetrisch
MAX_SPEED    = 3000       # RPM
MAX_ACCEL    = 255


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
    speed: int = 1000,
    accel: int = 20,
    timeout: float = 2.0,
) -> bool:
    """Fährt eine Achse auf eine Absolutposition (0xF5).

    Frame (exakt 8 Bytes):
      Byte0:   0xF5
      Byte1-2: speed (uint16, Big-Endian)
      Byte3:   accel (uint8)
      Byte4-6: position (int24, Zweierkomplement, Big-Endian)
      Byte7:   CRC (wird von _build_frame automatisch berechnet)

    `position` ist eine Koordinate, keine Strecke: Der Motor dreht von seiner
    aktuellen Position dorthin. Das Vorzeichen gibt die Seite des Nullpunkts
    an. Ob positive Werte CW oder CCW liegen, beschreibt das Handbuch
    widersprüchlich; das muss am Motor geprüft werden.

    Antwort-Status (resp[1]):
      0x00 = run fail  → return False
      0x01 = starting  → ok
      0x02 = complete  → ok

    Args:
        bus: CanBus-Instanz.
        can_id: CAN-ID.
        position: Zielposition in Encoder-Schritten (0x4000 = 1 Umdrehung),
                  -8388607 … 8388607.
        speed: Drehzahl in RPM, 1 … 3000. 0 ist nicht erlaubt, weil der
               Motor 0xF5 mit Drehzahl 0 als Stopp-Befehl versteht.
        accel: Beschleunigungsstufe, 0 … 255. Größer = schneller,
               aber 0 = ganz ohne Rampe.
        timeout: Wartezeit auf Antwort in Sekunden.

    Returns:
        True bei Erfolg, False bei Fehler. Bei Werten außerhalb der
        Grenzen wird nichts gesendet.
    """
    for name, value, low, high in (
        ("position", position, -MAX_POSITION, MAX_POSITION),
        ("speed", speed, 1, MAX_SPEED),
        ("accel", accel, 0, MAX_ACCEL),
    ):
        if not low <= value <= high:
            logger.error(
                "Absolutposition ID=0x%02X nicht gesendet: %s=%s außerhalb %d … %d",
                can_id,
                name,
                value,
                low,
                high,
            )
            return False

    params = (
        speed.to_bytes(2, "big")
        + bytes([accel])
        + position.to_bytes(3, "big", signed=True)
    )
    frame = _build_frame(can_id, CMD_MOVE_ABSOLUTE, params)

    logger.info(
        "Absolutposition ID=0x%02X: pos=%d, speed=%d, accel=%d",
        can_id,
        position,
        speed,
        accel,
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
    """Liest die aktuelle Encoder-Position einer Achse (0x30).

    Frame: [0x30, 0, 0, 0, 0, 0, 0, CRC]

    Antwort: [0x30, 0, 0, 0, 0, 0, 0, CRC]
    Position = int32 aus data[1:5]

    Returns:
        Position als int (Encoder-Schritte), oder None bei Fehler.
    """
    frame = _build_frame(can_id, CMD_READ_ENCODER)
    logger.debug("Lese Encoder ID=0x%02X", can_id)

    if not bus.send_message(can_id, frame):
        return None

    # Antwort: 8 Bytes, Position in Byte1-4
    resp = _expect_response(bus, CMD_READ_ENCODER, can_id, min_len=8, timeout=timeout)
    if resp is None:
        return None

    # Byte1-6: Position als 48-Bit Big-Endian
    position = int.from_bytes(resp[1:7], 'big', signed=True)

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
