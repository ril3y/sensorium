"""Host-side files: raw captures and baselines. Location: $SENSORIUM_DATA_DIR or ~/.sensorium."""
from __future__ import annotations

import json
import os
import re
import time
import wave
from pathlib import Path

import numpy as np


def data_dir() -> Path:
    d = Path(os.environ.get("SENSORIUM_DATA_DIR", Path.home() / ".sensorium"))
    d.mkdir(parents=True, exist_ok=True)
    return d


def _safe(name: str) -> str:
    s = re.sub(r"[^A-Za-z0-9_.-]+", "_", name).strip("._")
    if not s:
        raise ValueError("empty name")
    return s


def _reserve(d: Path, stem: str, fmt: str, sidecar: bool) -> Path:
    """Atomically claim a new file name (exclusive create), so concurrent exports never
    share or overwrite a file. The empty file is then written in place. With sidecar, the
    .json is claimed too; without, a name whose .json already exists is skipped, so a data
    file never pairs with an unrelated leftover sidecar."""
    n = 0
    while True:
        p = d / (f"{stem}.{fmt}" if n == 0 else f"{stem}_{n}.{fmt}")
        n += 1
        try:   # claim the data file and its .json sidecar, both or neither
            fd = os.open(p, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
        except FileExistsError:
            continue
        os.close(fd)
        side = p.with_suffix(p.suffix + ".json")
        if not sidecar:
            if side.exists():
                p.unlink()
                continue
            return p
        try:
            fd = os.open(side, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
        except FileExistsError:   # an orphan sidecar has this name: leave it, try the next
            p.unlink()
            continue
        os.close(fd)
        return p


def save_raw(samples: np.ndarray, rate: int, fmt: str = "wav", path: str | None = None,
             meta: dict | None = None) -> Path:
    """Write samples to `path` (default: a new unique file under captures/) and a .json
    sidecar with meta. Returns the path actually written."""
    fmt = fmt.lower()
    if fmt not in ("wav", "npy", "csv"):
        raise ValueError("format must be wav, npy or csv")
    if path is None:
        d = data_dir() / "captures"
        d.mkdir(exist_ok=True)
        dev = _safe(str((meta or {}).get("device") or "device"))
        stem = f"capture_{time.strftime('%Y%m%d_%H%M%S')}_{dev}_{(meta or {}).get('capture_id', 0)}"
        p = _reserve(d, stem, fmt, sidecar=bool(meta))
    else:
        p = Path(path).expanduser()
        if fmt == "npy" and p.suffix != ".npy":
            p = p.with_name(p.name + ".npy")   # numpy would add it anyway: return the real path
    p.parent.mkdir(parents=True, exist_ok=True)
    ch = 1 if samples.ndim == 1 else samples.shape[1]
    names = (meta or {}).get("channel_names") or (["sample"] if ch == 1 else [f"ch{i}" for i in range(ch)])
    scale = (meta or {}).get("scale")   # per-channel LSB per unit; csv then holds physical units
    if fmt == "wav":
        with wave.open(str(p), "wb") as w:
            w.setnchannels(ch)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(samples.astype("<i2").tobytes())
    elif fmt == "npy":
        np.save(p, samples)
    elif fmt == "csv":
        t = np.arange(len(samples)) / rate
        cols = samples.reshape(len(samples), ch)
        if scale:
            units = (meta or {}).get("units") or [""] * ch
            cols = cols / np.asarray(scale, dtype=float)
            header = ",".join(["t_s"] + [f"{n}_{u}" if u else n for n, u in zip(names, units)])
            fmts = ["%.6f"] + ["%.5f"] * ch
        else:
            header = ",".join(["t_s"] + names)
            fmts = ["%.6f"] + ["%d"] * ch
        np.savetxt(p, np.column_stack([t, cols]), delimiter=",", header=header, comments="", fmt=fmts)
    if meta:
        p.with_suffix(p.suffix + ".json").write_text(json.dumps(meta, indent=2))
    return p


# ---- baselines -------------------------------------------------------------

def baseline_path(name: str) -> Path:
    d = data_dir() / "baselines"
    d.mkdir(exist_ok=True)
    return d / f"{_safe(name)}.json"


def save_baseline(name: str, result: dict, request: dict, note: str = "",
                  source: dict | None = None) -> Path:
    """source: which device/board/mic recorded it, so comparisons can flag mismatches."""
    p = baseline_path(name)
    p.write_text(json.dumps({
        "name": name, "note": note, "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "source": source or {}, "request": request, "result": result,
    }, indent=2))
    return p


def load_baseline(name: str) -> dict:
    p = baseline_path(name)
    if not p.exists():
        raise FileNotFoundError(f"no baseline named {name!r}")
    return json.loads(p.read_text())


def list_baselines() -> list[dict]:
    out = []
    for p in sorted((data_dir() / "baselines").glob("*.json")):
        try:
            b = json.loads(p.read_text())
            src = b.get("source") or {}
            out.append({"name": b["name"], "saved_at": b.get("saved_at"), "note": b.get("note", ""),
                        "device": src.get("device"), "board": src.get("board"),
                        "sensor": src.get("sensor", "mic"), "duration_ms": b.get("request", {}).get("duration_ms")})
        except (ValueError, KeyError):
            continue
    return out


# ---- images ------------------------------------------------------------------

def png_bytes(rgb: np.ndarray, scale: int = 1) -> bytes:
    """Encode an (h, w, 3) uint8 array as PNG (no imaging library needed). scale > 1
    enlarges it with nearest-neighbour pixels, which keeps small screens crisp."""
    import struct
    import zlib
    if scale > 1:
        rgb = rgb.repeat(scale, axis=0).repeat(scale, axis=1)
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def save_screenshot(rgb: np.ndarray, path: str | None = None, scale: int = 1,
                    device: str = "device") -> Path:
    """Save a screenshot as PNG; by default a new file under <data dir>/screenshots."""
    if path:
        p = Path(path).expanduser()
        p.parent.mkdir(parents=True, exist_ok=True)
    else:
        d = data_dir() / "screenshots"
        d.mkdir(parents=True, exist_ok=True)
        p = _reserve(d, f"screen_{time.strftime('%Y%m%d_%H%M%S')}_{_safe(device)}", "png", sidecar=False)
    p.write_bytes(png_bytes(rgb, scale))
    return p
