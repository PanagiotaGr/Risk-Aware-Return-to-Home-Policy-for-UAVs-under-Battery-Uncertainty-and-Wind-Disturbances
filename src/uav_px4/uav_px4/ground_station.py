"""Provide the ground-station link that PX4's preflight check requires.

Sends only MAVLink HEARTBEAT to the simulator on this machine. It never arms,
changes modes or writes parameters. QGroundControl can be used instead.
"""

import socket
import struct
import time

HEARTBEAT_CRC_EXTRA = 50


def crc_x25(data: bytes) -> int:
    """Return the MAVLink checksum (CRC-16/MCRF4XX)."""
    crc = 0xFFFF
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def heartbeat(sequence: int) -> bytes:
    """Return one MAVLink 1 heartbeat of a ground station (system 255)."""
    payload = struct.pack('<IBBBBB', 0, 6, 8, 0, 4, 3)
    body = struct.pack('<BBBBB', len(payload), sequence & 0xFF, 255, 190, 0) + payload
    return b'\xfe' + body + struct.pack('<H', crc_x25(body + bytes([HEARTBEAT_CRC_EXTRA])))


def main() -> None:
    """Send heartbeats to the local PX4 ground-station port until stopped."""
    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sequence = 0
    try:
        while True:
            link.sendto(heartbeat(sequence), ('127.0.0.1', 18570))
            sequence += 1
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
