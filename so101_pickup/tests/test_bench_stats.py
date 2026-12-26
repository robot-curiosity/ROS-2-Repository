import pytest

from so101_pickup.bench_stats import decode_throttled, summarize_latency


def test_latency_summary_known_values():
    s = summarize_latency([float(i) for i in range(1, 101)])  # 1..100 ms
    assert s["n"] == 100 and s["mean_ms"] == 50.5 and s["median_ms"] == 50.5
    assert s["p95_ms"] == pytest.approx(95.05)
    assert s["fps"] == pytest.approx(1000 / 50.5)


def test_empty_latency_is_an_error_not_a_zero():
    with pytest.raises(ValueError):
        summarize_latency([])


def test_throttle_flags_decoded():
    assert decode_throttled("throttled=0x0") == []
    assert decode_throttled("throttled=0x50005") == [
        "under-voltage now", "throttled now", "under-voltage since boot", "throttled since boot"]
