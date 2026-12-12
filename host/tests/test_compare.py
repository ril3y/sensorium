from sensorium.client import _missing_ranges
from sensorium.compare import compare_results
import numpy as np


def test_band_and_peak_comparison():
    base = {"bands": [{"lo_hz": 20, "hi_hz": 250, "dbfs": -60.0}],
            "peaks": [{"hz": 100.0, "dbfs": -50.0}, {"hz": 400.0, "dbfs": -55.0}],
            "config": {"bin_hz": 15.6}}
    cur = {"bands": [{"lo_hz": 20, "hi_hz": 250, "dbfs": -54.0}],
           "peaks": [{"hz": 102.0, "dbfs": -45.0}, {"hz": 900.0, "dbfs": -40.0}],
           "config": {"bin_hz": 15.6}}
    r = compare_results(base, cur)
    assert r["bands"][0]["delta_db"] == 6.0
    assert r["peaks"]["matched"][0]["delta_db"] == 5.0
    assert r["peaks"]["new"][0]["hz"] == 900.0
    assert r["peaks"]["missing"][0]["hz"] == 400.0


def test_missing_ranges():
    got = {0: np.zeros(10), 20: np.zeros(10)}
    assert _missing_ranges(got, 40) == [(10, 10), (30, 10)]
    assert _missing_ranges({0: np.zeros(40)}, 40) == []
