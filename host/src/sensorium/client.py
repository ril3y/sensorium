"""Protocol client: request/response over any Transport, plus resumable raw fetch."""
from __future__ import annotations

import collections
import json
import queue
import struct
import threading
import time
from typing import Any, Callable

import numpy as np

from .protocol import FrameDecoder, MsgType, Frame, encode
from .transport import Transport


class DeviceError(RuntimeError):
    pass


class DeviceClient:
    def __init__(self, transport: Transport) -> None:
        self.t = transport
        self._dec = FrameDecoder()
        self._seq = 0
        self._lock = threading.Lock()                     # one request at a time
        self._waiting: dict[int, queue.Queue[Frame]] = {}
        self._events: collections.deque[dict] = collections.deque(maxlen=256)   # unsolicited, oldest first
        self._events_cv = threading.Condition()
        self._stop = threading.Event()
        self._reader: threading.Thread | None = None
        self.hello: dict | None = None

    # ---- lifecycle -------------------------------------------------------
    def open(self, hello_timeout: float = 5.0) -> dict:
        self.t.open()
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        deadline = time.time() + hello_timeout
        last: Exception | None = None
        while time.time() < deadline:            # the device may still be booting
            try:
                self.hello = self.request("hello", timeout=1.0)
                return self.hello
            except (TimeoutError, DeviceError) as e:
                last = e
        self.close()
        raise TimeoutError(f"no hello from device: {last}")

    def close(self) -> None:
        self._stop.set()
        if self._reader:
            self._reader.join(timeout=1)
        self.t.close()

    def __enter__(self) -> "DeviceClient":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    @property
    def crc_errors(self) -> int:
        return self._dec.crc_errors

    # ---- reader ----------------------------------------------------------
    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                data = self.t.read(0.05)
            except Exception:
                if self._stop.is_set():
                    return
                time.sleep(0.1)
                continue
            if not data:
                continue
            for f in self._dec.feed(data):
                if f.type == MsgType.EVENT:
                    try:
                        ev = json.loads(f.payload)
                    except ValueError:
                        continue
                    ev["host_time"] = time.time()
                    with self._events_cv:
                        self._events.append(ev)
                        self._events_cv.notify_all()
                    continue
                q = self._waiting.get(f.seq)
                if q is not None:
                    q.put(f)

    # ---- events ----------------------------------------------------------
    def events(self, kind: str | None = None, clear: bool = True) -> list[dict]:
        """Unsolicited device events received so far (e.g. button presses), oldest first.
        kind filters on the event's "event" field; clear removes the returned ones."""
        with self._events_cv:
            out = [e for e in self._events if kind is None or e.get("event") == kind]
            if clear:
                keep = [e for e in self._events if not (kind is None or e.get("event") == kind)]
                self._events.clear()
                self._events.extend(keep)
        return out

    def take_events(self, kind: str | None = None,
                    match: "Callable[[dict], bool] | None" = None) -> list[dict]:
        """Atomically removes and returns every queued event matching kind/match."""
        with self._events_cv:
            out, keep = [], []
            for e in self._events:
                ok = (kind is None or e.get("event") == kind) and (match is None or match(e))
                (out if ok else keep).append(e)
            self._events.clear()
            self._events.extend(keep)
        return out

    def wait_event(self, timeout: float, kind: str | None = None,
                   match: "Callable[[dict], bool] | None" = None) -> dict | None:
        """Waits for (and removes) the first queued or new event matching kind/match."""
        deadline = time.time() + timeout
        with self._events_cv:
            while True:
                for e in self._events:
                    if (kind is None or e.get("event") == kind) and (match is None or match(e)):
                        self._events.remove(e)
                        return e
                left = deadline - time.time()
                if left <= 0:
                    return None
                self._events_cv.wait(left)

    # ---- requests --------------------------------------------------------
    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFF or 1
        return self._seq

    def _send(self, cmd: str, params: dict) -> tuple[int, queue.Queue[Frame]]:
        seq = self._next_seq()
        q: queue.Queue[Frame] = queue.Queue()
        body = json.dumps({"cmd": cmd, **params}, separators=(",", ":")).encode()
        self._waiting[seq] = q
        try:
            self.t.write(encode(MsgType.REQUEST, seq, body))
        except BaseException:
            self._waiting.pop(seq, None)   # the caller's cleanup never runs if this raises
            raise
        return seq, q

    @staticmethod
    def _wait_response(q: "queue.Queue[Frame]", timeout: float) -> dict:
        deadline = time.time() + timeout
        while True:
            left = deadline - time.time()
            if left <= 0:
                raise TimeoutError("device did not respond")
            try:
                f = q.get(timeout=left)
            except queue.Empty:
                continue
            if f.type == MsgType.RESPONSE:
                return json.loads(f.payload)

    def request(self, cmd: str, timeout: float = 5.0, **params: Any) -> dict:
        params = {k: v for k, v in params.items() if v is not None}
        with self._lock:
            seq, q = self._send(cmd, params)
            try:
                resp = self._wait_response(q, timeout)
            finally:
                self._waiting.pop(seq, None)
        if not resp.get("ok", False):
            raise DeviceError(resp.get("error", "device error"))
        return resp

    def capture(self, duration_ms: int = 1000, pretrigger_ms: int = 0, **params: Any) -> dict:
        return self.request("capture", timeout=duration_ms / 1000 + 10,
                            duration_ms=duration_ms, pretrigger_ms=pretrigger_ms, **params)

    # ---- raw fetch -------------------------------------------------------
    def screenshot(self, timeout: float = 20.0) -> tuple[np.ndarray, dict]:
        """What the device screen shows, as an (height, width, 3) uint8 RGB array. The device
        keeps a RAM copy of its display (boards with PSRAM; see hello outputs.screenshot)."""
        with self._lock:
            seq, q = self._send("screenshot", {})
            try:
                meta = self._wait_response(q, 5.0)
                if not meta.get("ok"):
                    raise DeviceError(meta.get("error", "screenshot failed"))
                w, h = int(meta["width"]), int(meta["height"])
                img = np.zeros((h, w), dtype=np.uint16)
                have, deadline = 0, time.time() + timeout
                while have < h and time.time() < deadline:
                    try:
                        f = q.get(timeout=max(0.01, deadline - time.time()))
                    except queue.Empty:
                        break
                    if f.type != MsgType.DATA or len(f.payload) < 8:
                        continue
                    shot, row = struct.unpack_from("<II", f.payload)
                    if shot != meta["id"]:
                        continue
                    px = np.frombuffer(f.payload, dtype=">u2", offset=8).reshape(-1, w)
                    img[row:row + len(px)] = px
                    have += len(px)
            finally:
                self._waiting.pop(seq, None)
        if have < h:
            raise DeviceError(f"screenshot incomplete ({have} of {h} rows)")
        return rgb565_to_rgb(img), meta

    def _fetch_range(self, offset: int, count: int, got: dict[int, np.ndarray]) -> dict:
        with self._lock:
            seq, q = self._send("fetch", {"offset": offset, "count": count})
            try:
                meta = self._wait_response(q, 5.0)
                if not meta.get("ok"):
                    raise DeviceError(meta.get("error", "fetch failed"))
                need = meta["count"]                 # frames
                ch = int(meta.get("channels", 1))
                timeout = need * 2 * ch * 1.5 / self.t.bytes_per_second + 2.0
                deadline = time.time() + timeout
                have = 0
                while have < need and time.time() < deadline:
                    try:
                        f = q.get(timeout=max(0.01, deadline - time.time()))
                    except queue.Empty:
                        break
                    if f.type != MsgType.DATA or len(f.payload) < 8:
                        continue
                    cap_id, off = struct.unpack_from("<II", f.payload)
                    if cap_id != meta["capture_id"]:
                        continue
                    samples = np.frombuffer(f.payload, dtype="<i2", offset=8).copy()
                    if ch > 1:
                        samples = samples.reshape(-1, ch)
                    if off not in got:
                        got[off] = samples
                        have += len(samples)
            finally:
                self._waiting.pop(seq, None)
        return meta

    def fetch(self, retries: int = 3) -> tuple[np.ndarray, dict]:
        """Download the current capture as int16: shape (frames,) for mono sensors, (frames,
        channels) for multi-channel ones (imu: ax, ay, az[, gx, gy, gz]). Re-requests chunks
        that didn't arrive."""
        got: dict[int, np.ndarray] = {}
        meta = self._fetch_range(0, 0, got)
        total = meta["count"]
        if total == 0:   # analysis-only capture (no raw buffer): an empty, correctly shaped array
            ch = int(meta.get("channels", 1))
            return np.zeros((0, ch) if ch > 1 else (0,), dtype=np.int16), meta
        for _ in range(retries):
            missing = _missing_ranges(got, total)
            if not missing:
                break
            for off, cnt in missing:
                m = self._fetch_range(off, cnt, got)
                # A new capture between attempts would splice two recordings together.
                if m.get("capture_id") != meta.get("capture_id"):
                    raise DeviceError("capture changed during fetch (a new capture was taken); fetch again")
        missing = _missing_ranges(got, total)
        if missing:
            raise DeviceError(f"fetch incomplete, missing {missing}")
        data = np.concatenate([got[k] for k in sorted(got)])[:total]
        return data, meta


def rgb565_to_rgb(px: np.ndarray) -> np.ndarray:
    """RGB565 values to 8-bit RGB (bit replication, so full scale stays 255)."""
    px = px.astype(np.uint32)
    r, g, b = (px >> 11) & 0x1F, (px >> 5) & 0x3F, px & 0x1F
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], axis=-1).astype(np.uint8)


def _missing_ranges(got: dict[int, np.ndarray], total: int) -> list[tuple[int, int]]:
    out, pos = [], 0
    for off in sorted(got):
        if off > pos:
            out.append((pos, off - pos))
        pos = max(pos, off + len(got[off]))
    if pos < total:
        out.append((pos, total - pos))
    return out
