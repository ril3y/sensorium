import os
import random

from sensorium.protocol import FrameDecoder, MsgType, crc16, encode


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


def test_fetch_of_analysis_only_capture_returns_empty_array():
    # A capture with no raw buffer reports count 0: fetch must return an empty array.
    import numpy as np
    from sensorium.client import DeviceClient

    class Fake(DeviceClient):
        def __init__(self):
            pass

        def _fetch_range(self, offset, count, got):
            return {"ok": True, "count": 0, "channels": 3, "capture_id": 4, "rate": 1600}

    data, meta = Fake().fetch()
    assert data.shape == (0, 3) and data.dtype == np.int16 and meta["capture_id"] == 4


def test_save_raw_unique_default_names_and_real_npy_path(tmp_path, monkeypatch):
    import numpy as np
    from sensorium import storage
    monkeypatch.setenv("SENSORIUM_DATA_DIR", str(tmp_path))
    x = np.arange(10, dtype=np.int16)
    a = storage.save_raw(x, 1000, "wav", None, {"device": "dev-A", "capture_id": 1})
    b = storage.save_raw(x, 1000, "wav", None, {"device": "dev-A", "capture_id": 1})
    c = storage.save_raw(x, 1000, "wav", None, {"device": "dev-B", "capture_id": 1})
    assert len({a, b, c}) == 3 and all(p.exists() for p in (a, b, c))
    n = storage.save_raw(x, 1000, "npy", str(tmp_path / "out"), {"capture_id": 2})
    assert n.exists() and n.suffix == ".npy"


def test_send_failure_does_not_leave_a_waiter():
    from sensorium.client import DeviceClient

    class BadT:
        def write(self, b):
            raise OSError("link down")

    c = DeviceClient.__new__(DeviceClient)
    c._waiting = {}
    c._seq = 0
    c.t = BadT()
    c._next_seq = lambda: 7
    try:
        c._send("status", {})
    except OSError:
        pass
    assert c._waiting == {}


def test_save_raw_concurrent_default_names_never_collide(tmp_path, monkeypatch):
    import threading
    import numpy as np
    from sensorium import storage
    monkeypatch.setenv("SENSORIUM_DATA_DIR", str(tmp_path))
    x = np.arange(100, dtype=np.int16)
    out, start = [], threading.Barrier(8)

    def run():
        start.wait()
        out.append(storage.save_raw(x, 1000, "npy", None, {"device": "d", "capture_id": 1}))

    ts = [threading.Thread(target=run) for _ in range(8)]
    for t in ts: t.start()
    for t in ts: t.join()
    assert len(set(out)) == 8 and all(np.load(p).shape == (100,) for p in out)


def test_save_raw_skips_orphan_sidecar(tmp_path, monkeypatch):
    import numpy as np
    from sensorium import storage
    monkeypatch.setenv("SENSORIUM_DATA_DIR", str(tmp_path))
    monkeypatch.setattr(storage.time, "strftime", lambda f, *a: "20260101_000000")
    real = storage.save_raw(np.zeros(4, np.int16), 1000, "wav", None, {"device": "d", "capture_id": 9})
    orphan = real.with_suffix(real.suffix + ".json")
    real.unlink()                      # data gone, sidecar left behind
    orphan.write_text("keep me")
    p = storage.save_raw(np.zeros(4, np.int16), 1000, "wav", None, {"device": "d", "capture_id": 9})
    assert p != real and orphan.read_text() == "keep me"


def test_save_raw_without_meta_writes_no_sidecar(tmp_path, monkeypatch):
    import numpy as np
    from sensorium import storage
    monkeypatch.setenv("SENSORIUM_DATA_DIR", str(tmp_path))
    p = storage.save_raw(np.zeros(4, np.int16), 1000, "wav")
    assert p.exists() and not p.with_suffix(p.suffix + ".json").exists()


def test_png_and_rgb565_conversion(tmp_path):
    import zlib
    import numpy as np
    from sensorium.client import rgb565_to_rgb
    from sensorium.storage import png_bytes
    rgb = rgb565_to_rgb(np.array([[0xFFFF, 0xF800, 0x07E0, 0x001F, 0x0000]], dtype=np.uint16))
    assert rgb.tolist() == [[[255, 255, 255], [255, 0, 0], [0, 255, 0], [0, 0, 255], [0, 0, 0]]]
    png = png_bytes(rgb, scale=2)
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    w, h = int.from_bytes(png[16:20], "big"), int.from_bytes(png[20:24], "big")
    assert (w, h) == (10, 2)
    idat = png[33 + 8:]   # after IHDR chunk + IDAT length/type
    raw = zlib.decompress(idat[:int.from_bytes(png[33:37], "big")])
    assert len(raw) == h * (1 + w * 3)
