"""Host-side handling of multi-axis (imu) results: comparison and raw files."""
import csv

import numpy as np

from sensorium import storage
from sensorium.compare import compare_results


def _axis(rms, peak_hz, peak_db):
    return {"unit": "g", "stats": {"mean": 0.0, "rms": rms, "peak": rms * 3, "crest": 3.0},
            "peaks": [{"hz": peak_hz, "amp": 0.1, "db": peak_db}],
            "bands": [{"lo_hz": 10, "hi_hz": 50, "rms": rms}],
            "spectrum": {"bins": 4, "bin_width_hz": 100, "unit": "db_re_1g", "db": [-60, -40, -50, -70]}}


def _result(rms, vel):
    return {"config": {"bin_hz": 1.56},
            "axes": {"x": _axis(rms, 29.5, -20), "mag": _axis(rms, 29.5, -21)},
            "velocity_rms_mm_s": {"x": vel, "total": vel}}


def test_imu_compare_per_axis_and_velocity():
    c = compare_results(_result(0.01, 2.0), _result(0.02, 4.0))
    x = c["axes"]["x"]
    assert abs(x["stats"]["rms_dbfs"]["delta"] - 6.02) < 0.05     # doubling rms = +6 dB
    assert abs(x["bands"][0]["delta_db"] - 6.0) < 0.1
    assert x["peaks"]["matched"][0]["hz"] == 29.5
    assert x["spectrum"]["correlation"] == 1.0
    assert c["velocity_rms_mm_s"]["total"]["ratio"] == 2.0


def test_mic_compare_unchanged():
    r = {"stats": {"rms_dbfs": -30, "peak_dbfs": -20, "crest": 3},
         "bands": [{"lo_hz": 20, "hi_hz": 250, "dbfs": -40}], "peaks": []}
    c = compare_results(r, r)
    assert c["stats"]["rms_dbfs"]["delta"] == 0
    assert c["band_mean_abs_delta_db"] == 0


def test_multichannel_csv_in_units(tmp_path):
    frames = np.array([[4096, 0, -4096], [2048, 1024, 0]], dtype=np.int16)
    meta = {"channel_names": ["ax", "ay", "az"], "units": ["g", "g", "g"], "scale": [4096, 4096, 4096]}
    p = storage.save_raw(frames, 1600, "csv", str(tmp_path / "imu.csv"), meta)
    rows = list(csv.reader(open(p)))
    assert rows[0] == ["t_s", "ax_g", "ay_g", "az_g"]
    assert [float(v) for v in rows[1][1:]] == [1.0, 0.0, -1.0]
    assert float(rows[2][0]) == 1 / 1600


def test_multichannel_wav(tmp_path):
    import wave
    frames = np.zeros((100, 3), dtype=np.int16)
    p = storage.save_raw(frames, 800, "wav", str(tmp_path / "imu.wav"), {"channel_names": ["ax", "ay", "az"]})
    with wave.open(str(p)) as w:
        assert w.getnchannels() == 3 and w.getnframes() == 100
