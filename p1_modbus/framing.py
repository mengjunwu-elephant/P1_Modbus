"""Extract complete RTU frames from a byte stream using CRC validation."""

from __future__ import annotations

from p1_modbus.crc import verify_crc

SLAVE_ID = 0x2E
MIN_FRAME_LEN = 5  # slave + fc + at least 1 payload byte + crc16
MAX_FRAME_LEN = 512


def pop_first_frame(buf: bytearray) -> bytes | None:
    """
    Remove and return the first valid CRC-checked frame starting at SLAVE_ID,
    or None if no complete frame is available yet.

    P1 read/write responses have a one-byte data count at offset 4. Use that
    count before CRC validation so a valid-CRC prefix cannot truncate a frame.
    Other function codes retain the CRC-based fallback.
    """
    while buf and buf[0] != SLAVE_ID:
        del buf[0]

    if len(buf) < MIN_FRAME_LEN:
        return None

    if buf[1] in (0x03, 0x10):
        end = 7 + buf[4]  # slave, fc, address(2), count, data, CRC(2)
        if len(buf) < end:
            return None
        candidate = bytes(buf[:end])
        if verify_crc(candidate):
            del buf[:end]
            return candidate
        return None

    upper = min(len(buf), MAX_FRAME_LEN)
    for end in range(MIN_FRAME_LEN, upper + 1):
        candidate = bytes(buf[:end])
        if verify_crc(candidate):
            del buf[:end]
            return candidate
    return None
