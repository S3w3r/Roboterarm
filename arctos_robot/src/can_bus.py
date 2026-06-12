# can_bus.py
# CAN-Bus-Schnittstelle für CANable v2 unter Windows.
#
# Hardware-Voraussetzungen:
#   - CANable v2 Firmware: "candleLight" (nativer USB-CAN-Adapter)
#     oder "slcan" (seriell-zu-CAN). Hier: slcan-Modus.
#   - Treiber: Zadig (https://zadig.akeo.ie) – USB-Treiber auf
#     "WinUSB" oder "libusb-win32" umstellen (für slcand/slcan).
#     Alternativ: USB-Serial-Adapter-Treiber (CDC) für den CH340/CP210x.
#   - slcand: Kann unter Windows entfallen, wenn python-can direkt
#     mit Interface "slcan" auf den COM-Port zugreift.
#   - Oder: candleLight-Firmware flashen + "socketcan" via
#     SLCAN- oder PCAN-View-Ersatz. Hier reines slcan über seriell.
#
# Python-Dependencies:
#   pip install python-can
#
# Bus-Konfiguration:
#   Interface: slcan
#   Channel:   COM3 (anpassbar)
#   Bitrate:   500000

import logging
from typing import Optional

import can

logger = logging.getLogger(__name__)


class CanBus:
    """Verwaltet die CAN-Bus-Verbindung über den CANable v2 (slcan)."""

    def __init__(self, channel: str = "COM3", bitrate: int = 500000):
        self.channel = channel
        self.bitrate = bitrate
        self.bus: Optional[can.BusABC] = None

    def connect(self) -> bool:
        """Baut die slcan-Verbindung zum CANable auf."""
        try:
            self.bus = can.Bus(
                interface="slcan",
                channel=self.channel,
                bitrate=self.bitrate,
                timeout=1.0,
            )
            logger.info(
                "CAN-Bus verbunden: %s @ %d bit/s (slcan)", self.channel, self.bitrate
            )
            return True

        except can.CanError as exc:
            logger.error("CAN-Fehler beim Verbinden: %s", exc)
        except ValueError as exc:
            logger.error("Ungültiger Port oder Bitrate: %s", exc)
        except OSError as exc:
            logger.error(
                "Port %s nicht gefunden / nicht zugänglich: %s", self.channel, exc
            )
        except Exception as exc:
            logger.exception("Unerwarteter Fehler beim Bus-Verbindungsaufbau: %s", exc)

        return False

    def disconnect(self) -> None:
        """Schließt die CAN-Bus-Verbindung sauber."""
        if self.bus is not None:
            try:
                self.bus.shutdown()
                logger.info("CAN-Bus getrennt")
            except Exception as exc:
                logger.error("Fehler beim Trennen: %s", exc)
            finally:
                self.bus = None

    def is_connected(self) -> bool:
        """Prüft, ob die Bus-Verbindung aktiv ist."""
        return self.bus is not None and not self.bus.state.name == "STOPPED"

    def send_message(
        self, arbitration_id: int, data: bytes, timeout: float = 1.0
    ) -> bool:
        """Sendet eine CAN-Nachricht.

        Args:
            arbitration_id: CAN-ID (11-Bit oder 29-Bit).
            data: Nutzdaten (0–8 Bytes).
            timeout: Zeitlimit für das Senden in Sekunden.

        Returns:
            True bei Erfolg, False bei Fehler.
        """
        if not self.is_connected():
            logger.warning("Senden fehlgeschlagen: Bus nicht verbunden")
            return False

        msg = can.Message(
            arbitration_id=arbitration_id,
            data=data,
            is_extended_id=False,
        )

        try:
            self.bus.send(msg, timeout=timeout)
            logger.debug("Gesendet: ID=0x%02X, Data=%s", arbitration_id, data.hex())
            return True

        except can.CanError as exc:
            logger.error("CAN-Sendefehler (ID=0x%02X): %s", arbitration_id, exc)
        except OSError as exc:
            logger.error("Bus-Fehler beim Senden: %s", exc)
        except Exception as exc:
            logger.exception("Unerwarteter Fehler beim Senden: %s", exc)

        return False

    def receive_message(self, timeout: float = 1.0) -> Optional[can.Message]:
        """Empfängt eine CAN-Nachricht (blockierend).

        Args:
            timeout: Maximale Wartezeit in Sekunden.

        Returns:
            can.Message oder None bei Timeout/Fehler.
        """
        if not self.is_connected():
            logger.warning("Empfang fehlgeschlagen: Bus nicht verbunden")
            return None

        try:
            msg = self.bus.recv(timeout=timeout)
            if msg is None:
                logger.debug("Timeout beim CAN-Empfang")
                return None

            logger.debug(
                "Empfangen: ID=0x%02X, Data=%s", msg.arbitration_id, msg.data.hex()
            )
            return msg

        except can.CanError as exc:
            logger.error("CAN-Empfangsfehler: %s", exc)
        except OSError as exc:
            logger.error("Bus-Fehler beim Empfang: %s", exc)
        except Exception as exc:
            logger.exception("Unerwarteter Fehler beim Empfang: %s", exc)

        return None

    def flush_rx_buffer(self) -> int:
        """Leert den Empfangspuffer (liest alle wartenden Nachrichten).

        Returns:
            Anzahl der verworfenen Nachrichten.
        """
        count = 0
        while self.receive_message(timeout=0.1) is not None:
            count += 1
        if count > 0:
            logger.info("RX-Puffer geleert: %d Nachrichten verworfen", count)
        return count

    def __enter__(self):
        """Context-Manager: automatisch verbinden."""
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context-Manager: automatisch trennen."""
        self.disconnect()
