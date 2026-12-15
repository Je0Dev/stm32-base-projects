import logging
import socket
import sys
import time
from typing import Optional

import serial
import serial.tools.list_ports

# Leave as None to auto-detect ST-LINK Virtual COM Port, or set e.g. "COM4" / "/dev/ttyACM0"
MANUAL_PORT: Optional[str] = None
BAUD_RATE = 115200

UNITY_IP = "127.0.0.1"
UNITY_PORT = 5007

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s.%(msecs)03d | STM32 BRIDGE | %(levelname)-7s | %(message)s",
    datefmt="%H:%M:%S",
    stream=sys.stdout,
)
log = logging.getLogger("stm32_jlab")


def find_stm32_port() -> Optional[str]:
    if MANUAL_PORT:
        return MANUAL_PORT

    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".upper()
        if "STLINK" in desc or "STM" in desc or "0483" in (p.hwid or "").upper():
            log.info("Auto-detected STM32 port: %s (%s)", p.device, p.description)
            return p.device

    log.warning("Could not auto-detect ST-LINK port. Available serial ports:")
    for p in ports:
        log.warning("  - %s : %s [%s]", p.device, p.description, p.hwid)
    return None


def main():
    port = find_stm32_port()
    if not port:
        log.error("Plug in the NUCLEO-F446RE (CN1 USB) or set MANUAL_PORT in this script.")
        return

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    packet_count = 0

    try:
        with serial.Serial(port, BAUD_RATE, timeout=0.5) as ser:
            log.info("Opened %s at %d baud.", port, BAUD_RATE)
            log.info("Forwarding STM32 commands to Unity at %s:%d (Press B1 on board, Ctrl+C to stop)...", UNITY_IP, UNITY_PORT)

            while True:
                raw_line = ser.readline()
                if not raw_line:
                    continue

                text = raw_line.decode("utf-8", errors="ignore").strip()
                if not text:
                    continue

                if text.startswith("MODE:"):
                    packet_count += 1
                    udp_sock.sendto(text.encode("utf-8"), (UNITY_IP, UNITY_PORT))
                    log.info("PKT #%04d | STM32 -> '%s' -> Unity (%s:%d)", packet_count, text, UNITY_IP, UNITY_PORT)
                else:
                    log.debug("Ignored non-mode serial line: '%s'", text)

    except serial.SerialException as exc:
        log.error("Serial error on %s: %s (Close STM32CubeIDE serial monitor if it is using this port.)", port, exc)
    except KeyboardInterrupt:
        log.info("Stopped by user.")
    finally:
        udp_sock.close()


if __name__ == "__main__":
    main()
