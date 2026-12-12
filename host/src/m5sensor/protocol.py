"""Wire framing, mirror of firmware/src/proto/frame.h.

    [0xA5][0x5A][ver u8][type u8][seq u16 LE][len u16 LE][payload][crc16 LE]

crc16 = CRC-16/CCITT-FALSE over ver..payload.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

MAGIC = b"\xa5\x5a"
VERSION = 1
HEADER_LEN = 8
MAX_PAYLOAD = 16384


class MsgType(IntEnum):
    REQUEST = 1
    RESPONSE = 2
    EVENT = 3
    DATA = 4


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type: MsgType, seq: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = struct.pack("<BBHH", VERSION, int(msg_type), seq & 0xFFFF, len(payload)) + payload
    return MAGIC + body + struct.pack("<H", crc16(body))


@dataclass
class Frame:
    type: MsgType
    seq: int
    payload: bytes
    version: int = VERSION


class FrameDecoder:
    """Incremental decoder. Skips noise (boot logs, debug text) and resyncs after bad CRCs."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        out: list[Frame] = []
        buf = self._buf
        while True:
            i = buf.find(MAGIC)
            if i < 0:
                # Keep a trailing 0xA5 that might start the next magic.
                del buf[: max(0, len(buf) - 1)]
                break
            if i:
                del buf[:i]
            if len(buf) < HEADER_LEN:
                break
            ver, typ, seq, length = struct.unpack_from("<BBHH", buf, 2)
            if length > MAX_PAYLOAD:
                del buf[:1]
                continue
            total = HEADER_LEN + length + 2
            if len(buf) < total:
                break
            body = bytes(buf[2 : HEADER_LEN + length])
            (crc,) = struct.unpack_from("<H", buf, HEADER_LEN + length)
            if crc != crc16(body):
                self.crc_errors += 1
                del buf[:1]
                continue
            try:
                mtype = MsgType(typ)
            except ValueError:
                del buf[:total]
                continue
            out.append(Frame(mtype, seq, body[6:], ver))
            del buf[:total]
        return out
