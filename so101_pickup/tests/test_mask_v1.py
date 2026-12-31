"""Compatibility with MASK_INTERFACE.md: rectified 256x256 masks in bursts of 1-5 frames."""
import re
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import mask_v1 as mv
from so101_pickup.cube_v1 import ClockMap
from tests.synth_cam import K
from tests.test_table_calib import CAM, calibrate

DOC = " ".join((Path(__file__).resolve().parents[2] / "MASK_INTERFACE.md").read_text(encoding="utf-8-sig").split())
CLOCK = ClockMap(100.0, 0.001)


def raw_mask(corners_mm, z):
    """Raw (distorted) image mask of a polygon at height z, by testing each pixel's true position."""
    cal = calibrate(noise=0.0, frame="arm_base")
    p = CAM.project(corners_mm, z=z)
    lo, hi = np.floor(p.min(0)).astype(int) - 2, np.ceil(p.max(0)).astype(int) + 3
    m = np.zeros((K.height, K.width), np.uint8)
    c = np.asarray(corners_mm, float)
    e = np.roll(c, -1, 0) - c
    for v in range(lo[1], hi[1]):
        for u in range(lo[0], hi[0]):
            q = np.array(cal.pixel_to_mm(u, v, height_mm=z, margin_mm=60).xy_mm)
            d = q - c
            m[v, u] = np.all(e[:, 0] * d[:, 1] - e[:, 1] * d[:, 0] >= 0)
    return m


def box(x, y, w, h):
    return np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], float)


def test_constants_match_the_document():
    assert "X = (107 + column)/1000 m and Y = (row − 128)/1000 m" in DOC and "256 by 256 uint8" in DOC
    assert "plane 12 mm above the table" in DOC and re.search(r"at most 100 ms old", DOC)
    assert mv.cell_to_mm(0, 0) == (107, -128) and mv.cell_to_mm(200, 50) == (157, 72)


def test_rectified_mask_has_the_documented_axes_scale_and_position():
    rect = mv.Rectifier(calibrate(noise=0.0, frame="arm_base"), plane_mm=24.0)
    m = rect(raw_mask(box(220, 20, 40, 16), 24.0))          # long in X, positive Y
    assert m.shape == (256, 256) and m.dtype == np.uint8 and set(np.unique(m)) == {0, 1}
    r, c = np.nonzero(m)
    assert abs(107 + c.mean() - 240) < 0.7 and abs(r.mean() - 128 - 28) < 0.7
    assert abs((np.ptp(c) + 1) - 40) <= 1.5 and abs((np.ptp(r) + 1) - 16) <= 1.5


def test_using_the_wrong_plane_height_shifts_the_mask():
    cal, raw = calibrate(noise=0.0, frame="arm_base"), raw_mask(box(300, 100, 24, 24), 24.0)
    right, wrong = (np.argwhere(mv.Rectifier(cal, plane_mm=z)(raw)).mean(0) for z in (24.0, 12.0))
    assert 1.5 < np.linalg.norm(right - wrong) < 6


def test_rectifier_refuses_other_frames_and_image_sizes():
    with pytest.raises(mv.MaskRejected, match="frame"):
        mv.Rectifier(calibrate(noise=0.0), plane_mm=12.0)
    with pytest.raises(mv.MaskRejected, match="size"):
        mv.Rectifier(calibrate(noise=0.0, frame="arm_base"), 12.0)(np.zeros((100, 100), np.uint8))


def grid(r0=100, c0=100, size=24):
    m = np.zeros((256, 256), np.uint8)
    m[r0:r0 + size, c0:c0 + size] = 1
    return m


def test_good_mask_passes_and_each_defect_is_named():
    assert mv.mask_problem(grid()) is None
    two = grid() | grid(180, 180)
    assert "objects" in mv.mask_problem(two)
    assert "tiny" in mv.mask_problem(grid(size=5)) and "empty" in mv.mask_problem(grid(size=0))
    assert "cropped" in mv.mask_problem(grid(0, 100))
    assert "0 and 1" in mv.mask_problem(grid() * 255) and "uint8" in mv.mask_problem(grid().astype(float))
    speck = grid()
    speck[10, 10] = 1
    assert mv.mask_problem(speck) is None        # an isolated noise pixel is not a second object


def burst(ages=(0.0, 0.01, 0.02, 0.03, 0.04), **kw):
    a = dict(track="t", calibration="c", now_mono=10.0, clock=CLOCK)
    return mv.make_burst([(10.0 - x, grid()) for x in ages], **{**a, **kw})


def test_burst_is_newest_first_in_receiver_time():
    b = burst()
    assert [round(t, 3) for t, _ in b.frames] == [110.0, 109.99, 109.98, 109.97, 109.96]
    assert mv.admission_problem(b, 110.0, "t", "c") is None


def test_frames_given_in_any_order_are_sorted():
    b = burst(ages=(0.02, 0.0, 0.01))
    assert [t for t, _ in b.frames] == sorted((t for t, _ in b.frames), reverse=True)


@pytest.mark.parametrize("kw,why", [
    ({"ages": (0.0, 0.0995)}, "stale"), ({"ages": (0.0, 0.0)}, "same exposure"), ({"ages": ()}, "frames"),
    ({"ages": tuple(0.01 * i for i in range(6))}, "frames"), ({"ages": (-0.01,)}, "future"), ({"clock": None}, "clock"),
    ({"after_mono": 9.995}, "outcome"), ({"processing_s": 0.07}, "stale"),
])
def test_bad_bursts_are_not_sent(kw, why):
    with pytest.raises(mv.MaskRejected, match=why):
        burst(**kw)


def test_burst_spanning_movement_is_discarded():
    with pytest.raises(mv.MaskRejected, match="moved"):
        mv.make_burst([(10.0, grid()), (9.98, grid(106, 100))], "t", "c", 10.0, CLOCK)


def test_mock_admission_checks_identity():
    b = burst()
    assert mv.admission_problem(b, 110.0, "other", "c") == "track"
    assert mv.admission_problem(b, 110.0, "t", "other") == "calibration"
    assert mv.admission_problem(b, 110.2, "t", "c") == "stale"


def test_save_and_load(tmp_path):
    b = burst()
    mv.save(b, tmp_path / "b.npz")
    c = mv.load(tmp_path / "b.npz")
    assert (c.track, c.calibration, c.plane_mm) == (b.track, b.calibration, b.plane_mm)
    assert all(t == u and (m == n).all() for (t, m), (u, n) in zip(b.frames, c.frames))


def flood(m):
    todo, sizes = set(map(tuple, np.argwhere(m))), []
    while todo:
        stack, n = [todo.pop()], 0
        while stack:
            r, c = stack.pop()
            n += 1
            for q in ((r + i, c + j) for i in (-1, 0, 1) for j in (-1, 0, 1)):
                if q in todo:
                    todo.remove(q)
                    stack.append(q)
        sizes.append(n)
    return sorted(sizes, reverse=True)


def test_component_sizes_match_a_plain_flood_fill():
    rng = np.random.default_rng(0)
    for density in (0.05, 0.3, 0.42, 0.7):
        m = (rng.random((40, 60)) < density).astype(np.uint8)
        assert mv._components(m) == flood(m)
