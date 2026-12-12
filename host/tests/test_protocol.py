import os
import random

from m5sensor.protocol import FrameDecoder, MsgType, crc16, encode


def test_crc_known_vector():
    assert crc16(b"123456789") == 0x29B1   # CRC-16/CCITT-FALSE check value


def test_roundtrip_with_noise_and_split_reads():
    frames = [encode(MsgType.RESPONSE, i, os.urandom(random.randint(0, 3000))) for i in range(20)]
    stream = b"ets Jun  8 boot noise\r\n" + b"".join(b"\x00\xa5junk" + f for f in frames)
    dec = FrameDecoder()
    got = []
    i = 0
    while i < len(stream):
        n = random.randint(1, 700)
        got += dec.feed(stream[i : i + n])
        i += n
    assert [f.seq for f in got] == list(range(20))
    assert dec.crc_errors == 0


def test_corrupted_frame_is_dropped_and_decoder_resyncs():
    a = bytearray(encode(MsgType.RESPONSE, 1, b'{"ok":true}'))
    a[12] ^= 0xFF
    b = encode(MsgType.RESPONSE, 2, b'{"ok":true}')
    dec = FrameDecoder()
    got = dec.feed(bytes(a) + b)
    assert [f.seq for f in got] == [2]
    assert dec.crc_errors == 1
