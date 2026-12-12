"""Generic comparison of two analysis results (device capture outputs). No domain logic."""
from __future__ import annotations

import math


def _r(x: float, n: int = 1) -> float:
    return round(float(x), n)


def compare_results(base: dict, cur: dict, peak_tol_hz: float | None = None) -> dict:
    """Mono results (mic) compare directly. Multi-axis results (imu: "axes" with x, y, z, mag,
    ...) compare axis by axis, plus velocity; levels are in dB re 1 unit there."""
    if "axes" in base or "axes" in cur:
        bin_hz = cur.get("config", {}).get("bin_hz")
        out: dict = {"axes": {}}
        for name, ca in (cur.get("axes") or {}).items():
            ba = (base.get("axes") or {}).get(name)
            if ba:
                out["axes"][name] = _compare_one(_axis_as_levels(ba), _axis_as_levels(ca),
                                                 peak_tol_hz, bin_hz)
        bv, cv = base.get("velocity_rms_mm_s"), cur.get("velocity_rms_mm_s")
        if bv and cv:
            out["velocity_rms_mm_s"] = {k: {"baseline": bv[k], "current": cv[k],
                                            "ratio": _r(cv[k] / bv[k], 2) if bv[k] else None}
                                        for k in ("x", "y", "z", "total") if k in bv and k in cv}
        return out
    return _compare_one(base, cur, peak_tol_hz, cur.get("config", {}).get("bin_hz"))


def _db20(x: float) -> float:
    return 20 * math.log10(max(abs(x), 1e-9))


def _axis_as_levels(a: dict) -> dict:
    """Map an imu axis result onto the mic result shape, with levels in dB re 1 unit."""
    out = {"spectrum": a.get("spectrum")}
    st = a.get("stats")
    if st:
        out["stats"] = {"rms_dbfs": _db20(st["rms"]), "peak_dbfs": _db20(st["peak"]),
                        "crest": st["crest"], "mean": st["mean"]}
    out["bands"] = [{"lo_hz": b["lo_hz"], "hi_hz": b["hi_hz"], "dbfs": _db20(b["rms"])}
                    for b in a.get("bands", [])]
    out["peaks"] = [{"hz": p["hz"], "dbfs": p["db"]} for p in a.get("peaks", [])]
    return out


def _compare_one(base: dict, cur: dict, peak_tol_hz: float | None, bin_hz: float | None) -> dict:
    out: dict = {}

    bs, cs = base.get("stats"), cur.get("stats")
    if bs and cs:
        out["stats"] = {k: {"baseline": _r(bs[k], 3), "current": _r(cs[k], 3), "delta": _r(cs[k] - bs[k], 2)}
                        for k in ("rms_dbfs", "peak_dbfs", "crest", "mean") if k in bs and k in cs}

    bb = {(b["lo_hz"], b["hi_hz"]): b["dbfs"] for b in base.get("bands", [])}
    deltas = []
    bands_out = []
    for b in cur.get("bands", []):
        key = (b["lo_hz"], b["hi_hz"])
        if key in bb:
            d = b["dbfs"] - bb[key]
            deltas.append(d)
            bands_out.append({"lo_hz": key[0], "hi_hz": key[1], "baseline_dbfs": _r(bb[key]),
                              "current_dbfs": _r(b["dbfs"]), "delta_db": _r(d)})
    if bands_out:
        out["bands"] = bands_out
        out["band_mean_abs_delta_db"] = _r(sum(abs(d) for d in deltas) / len(deltas), 2)
        worst = max(bands_out, key=lambda x: abs(x["delta_db"]))
        out["band_largest_change"] = worst

    bsp, csp = base.get("spectrum"), cur.get("spectrum")
    if bsp and csp:
        if bsp.get("bins") == csp.get("bins") and bsp.get("bin_width_hz") == csp.get("bin_width_hz"):
            a, b = bsp["db"], csp["db"]
            diffs = [y - x for x, y in zip(a, b)]
            imax = max(range(len(diffs)), key=lambda i: abs(diffs[i]))
            out["spectrum"] = {
                "mean_abs_delta_db": _r(sum(abs(d) for d in diffs) / len(diffs), 2),
                "max_delta_db": _r(diffs[imax]),
                "max_delta_at_hz": _r((imax + 0.5) * csp["bin_width_hz"]),
                "correlation": _r(_corr(a, b), 3),
            }
        else:
            out["spectrum"] = {"error": "spectra use different bins; capture with the baseline's settings"}

    bp, cp = base.get("peaks", []), cur.get("peaks", [])
    if bp or cp:
        tol = peak_tol_hz or max(2.0 * (bin_hz or 15.0), 5.0 if (bin_hz or 15.0) > 2 else 1.0)
        matched, new = [], []
        used = set()
        for p in cp:
            j = min((j for j in range(len(bp)) if j not in used),
                    key=lambda j: abs(bp[j]["hz"] - p["hz"]), default=None)
            if j is not None and abs(bp[j]["hz"] - p["hz"]) <= tol:
                used.add(j)
                matched.append({"hz": p["hz"], "baseline_hz": bp[j]["hz"],
                                "delta_db": _r(p["dbfs"] - bp[j]["dbfs"])})
            else:
                new.append(p)
        out["peaks"] = {"tolerance_hz": _r(tol), "matched": matched, "new": new,
                        "missing": [bp[j] for j in range(len(bp)) if j not in used]}
    return out


def _corr(a: list[float], b: list[float]) -> float:
    n = len(a)
    ma, mb = sum(a) / n, sum(b) / n
    va = sum((x - ma) ** 2 for x in a)
    vb = sum((y - mb) ** 2 for y in b)
    if va == 0 or vb == 0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(va * vb)
