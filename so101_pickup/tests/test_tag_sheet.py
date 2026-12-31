"""AprilTag sheet -> camera mapping: numbers with a known camera, then the printed PDF seen through the real tag reader."""
import json
from pathlib import Path
import sys
import time

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "vision")]
import aim_session as ai  # noqa: E402
import calibrate_camera as cc  # noqa: E402
from so101_pickup import tag_sheet as ts  # noqa: E402
from so101_pickup.camera_calib import build_calibration, load_camera_calibration  # noqa: E402

SIZE = (640, 480)


class View:
    """Known camera, written separately from tag_sheet.Camera. Metres, arm base frame."""

    def __init__(self, down=60.0, yaw=0.0, roll=0.0, pos=(-0.05, 0.02, 0.45), f=627.0, k1=-0.05, centre=(325.0, 234.0)):
        d, y, r = np.radians([down, yaw, roll])
        fw = np.array([np.cos(d) * np.cos(y), np.cos(d) * np.sin(y), -np.sin(d)])
        right = np.array([np.sin(y), -np.cos(y), 0])
        low = np.cross(fw, right)
        self.R = np.array([right * np.cos(r) + low * np.sin(r), low * np.cos(r) - right * np.sin(r), fw])
        self.C, self.f, self.k1, self.centre = np.array(pos) + [0, 0, ts.TABLE_Z], f, k1, np.array(centre)

    def px(self, xy, z):
        q = (np.c_[np.reshape(xy, (-1, 2)), np.full(np.size(xy) // 2, z)] - self.C) @ self.R.T
        n = q[:, :2] / q[:, 2:]
        return self.f * n * (1 + self.k1 * np.sum(n * n, axis=1, keepdims=True)) + self.centre

    def tags(self, noise=0.3, seed=0):
        rng = np.random.default_rng(seed)
        out = {i: self.px(ts.corners_m(i), ts.TABLE_Z) + rng.normal(0, noise, (4, 2)) for i in ts.TAGS}
        return {i: c for i, c in out.items() if (c > 0).all() and (c < SIZE).all()}


GRID = np.array([[f / 100 + ts.PAN_AXIS_X, left / 100] for f in (16, 18.5, 21) for left in (-8, 0, 8)])
VIEWS = [View(), View(down=66, yaw=4, roll=-3, pos=(-0.02, -0.01, 0.48)), View(f=940.0, k1=0.03, pos=(-0.14, 0.0, 0.62))]


def item_error_mm(cal, view, height=0.06):
    """Worst error for the middle of an item of this height, over the pickup area."""
    px = view.px(GRID, ts.TABLE_Z + height / 2)
    return max(np.hypot(*np.subtract(cal.pixel_to_table(*p)[:2], g)) * 1000 for p, g in zip(px, GRID))


@pytest.mark.parametrize("view", VIEWS)
def test_a_moved_camera_needs_only_another_look(view):
    cal, info = ts.calibrate(view.tags(), SIZE, 0.0126, 0.06)
    assert cal.validated and item_error_mm(cal, view) < 2
    assert cal.pixel_to_table(300, 200)[2] == 0.0126
    assert abs(info["up_cm"] - (view.C[2] - ts.TABLE_Z) * 100) < 4


def test_item_height_matters_and_old_mapping_does_not_survive_a_move():
    flat, _ = ts.calibrate(VIEWS[0].tags(), SIZE, 0.0126, 0.0)
    assert item_error_mm(flat, VIEWS[0]) > 10
    old, _ = ts.calibrate(VIEWS[0].tags(), SIZE, 0.0126, 0.06)
    assert item_error_mm(old, VIEWS[1]) > 20


def test_hidden_and_wrong_tags():
    seen = VIEWS[0].tags()
    some = {i: seen[i] for i in list(seen)[::2]}
    assert item_error_mm(ts.calibrate(some, SIZE, 0.0126, 0.06)[0], VIEWS[0]) < 2
    for bad in seen:
        wrong = {**seen, bad: seen[bad] + [[15, 0], [0, 0], [0, 0], [4, 9]]}
        cal, info = ts.calibrate(wrong, SIZE, 0.0126, 0.06)
        assert info["dropped"] == [bad] and item_error_mm(cal, VIEWS[0]) < 2
    with pytest.raises(ts.TagError, match="need 7"):
        ts.calibrate({i: seen[i] for i in list(seen)[:5]}, SIZE, 0.0126, 0.06)
    with pytest.raises(ts.TagError, match="one part"):
        ts.calibrate({i: seen[i] for i in seen if ts.TAGS[i][0] < 16}, SIZE, 0.0126, 0.06)


def test_frames_are_combined_and_movement_is_refused():
    frames = [VIEWS[0].tags(seed=s) for s in range(6)]
    frames[0][400] = frames[0][8]                                   # not on the sheet
    one_look = {i: c for i, c in frames[1].items() if i != 3}
    assert set(ts.combine([one_look] * 2 + frames[:2])) == set(frames[1]) - {3}
    with pytest.raises(ts.TagError, match="moving"):
        ts.combine([{i: c + 3 * s for i, c in f.items()} for s, f in enumerate(frames)])


@pytest.fixture
def files(tmp_path, monkeypatch):
    monkeypatch.setattr(cc, "PTS", tmp_path / "camera_points.jsonl")
    monkeypatch.setattr(cc, "CAMERA_CAL_PATH", tmp_path / "camera_table.json")
    monkeypatch.setattr(ai, "start_camera", lambda: None)
    return tmp_path


def look(monkeypatch, view):
    monkeypatch.setattr(ai, "see_tags", lambda: (SIZE, [view.tags(seed=s) for s in range(6)]))


class Args:
    item_cm = 6.0


class NoArgs:
    item_cm = None
    turn = False


def test_session_replaces_the_nine_spots_only_after_yes_then_follows_the_camera(files, monkeypatch, capsys):
    spots = [[f / 100 + ts.PAN_AXIS_X, left / 100] for f, left in ai.SPOTS]
    rows = [[*map(float, p), *s] for p, s in zip(VIEWS[0].px(spots, ts.TABLE_Z + 0.03), spots)]
    cc.PTS.write_text("".join(json.dumps({"px": r[:2], "xy_m": r[2:]}) + "\n" for r in rows))
    build_calibration(rows[:6], rows[6:], cc.plane_z()).save(cc.CAMERA_CAL_PATH)
    before = cc.CAMERA_CAL_PATH.read_text()

    look(monkeypatch, VIEWS[1])
    ai.look_again(Args)                                             # nine-spot calibration: pick leaves it alone
    monkeypatch.setattr("builtins.input", lambda _: "no")
    look(monkeypatch, VIEWS[0])
    with pytest.raises(SystemExit):
        ai.tags(Args)
    assert cc.CAMERA_CAL_PATH.read_text() == before

    monkeypatch.setattr("builtins.input", lambda _: "yes")
    ai.tags(Args)
    assert [p.read_text() for p in files.glob("camera_table.2*.json")] == [before]
    assert int(capsys.readouterr().out.split("largest ")[-1].split(" mm")[0]) < 2
    assert item_error_mm(load_camera_calibration(cc.CAMERA_CAL_PATH), VIEWS[0]) < 2

    look(monkeypatch, VIEWS[1])
    ai.look_again(NoArgs)                                           # item height remembered; camera moved: `pick` corrects itself
    assert item_error_mm(load_camera_calibration(cc.CAMERA_CAL_PATH), VIEWS[1]) < 2


def test_where_and_pick_use_one_item_height(files, monkeypatch, capsys):
    from so101_pickup import runtime
    class Small:
        item_cm = 3.8
    look(monkeypatch, VIEWS[0])
    ai.tags(Small)
    look(monkeypatch, VIEWS[1])                                     # the camera moved since
    ball = VIEWS[1].px([[0.19 + ts.PAN_AXIS_X, 0.0]], ts.TABLE_Z + 0.019)[0]
    sheet = VIEWS[1].px([[0.10, 0.10], [0.10, -0.10], [0.30, 0.10], [0.30, -0.10]], ts.TABLE_Z)

    def box(lo, hi, conf):
        return {"x1": lo[0], "y1": lo[1], "x2": hi[0], "y2": hi[1], "conf": conf, "cls": 0}

    def state():
        t = time.time()
        return {"frame_id": t, "frame_time": t, "error": "", "detections": [box(ball - 18, ball + 18, 0.6), box(sheet.min(0), sheet.max(0), 0.9)]}
    monkeypatch.setattr(runtime, "vision_state", state)
    keys = iter(["", "q"])
    monkeypatch.setattr("builtins.input", lambda _: next(keys))
    ai.where(NoArgs)
    assert "Nearest printed spot is 9, 0.0 cm away" in capsys.readouterr().out

    ran = []
    monkeypatch.setattr(ai.subprocess, "run", lambda cmd, **k: ran.append(cmd) or type("R", (), {"returncode": 0}))
    monkeypatch.setattr("builtins.input", lambda _: "no")
    with pytest.raises(SystemExit, match="not executed"):
        ai.pick(NoArgs)
    assert len(ran) == 1 and "--execute" not in ran[0] and ran[0][-4:] == ["--item-cm", "3.8", "--lower-cm", "1"]


def test_pick_stops_when_the_tags_cannot_be_seen(files, monkeypatch):
    look(monkeypatch, VIEWS[0])
    ai.tags(Args)
    monkeypatch.setattr(ai, "see_tags", lambda: (SIZE, [{}] * 6))
    ran = []
    monkeypatch.setattr(ai.subprocess, "run", lambda *a, **k: ran.append(a))
    with pytest.raises(SystemExit, match="only 0 usable tags"):
        ai.pick(Args)
    assert not ran


def test_frames_come_from_the_preview_and_the_repeated_first_one_is_skipped(tmp_path, monkeypatch):
    import io
    body = b"".join(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(j) + j + b"\r\n"
                    for j in [b"old\nContent-Length: 9\n", b"a\r\n", b"b", b"c"])
    monkeypatch.setattr(ai.urllib.request, "urlopen", lambda *a, **k: io.BytesIO(body))
    ai.grab_frames(tmp_path, count=3)
    assert [p.read_bytes() for p in sorted(tmp_path.iterdir())] == [b"a\r\n", b"b", b"c"]
    with pytest.raises(OSError, match="only 3 new"):
        ai.grab_frames(tmp_path, count=5)


@pytest.mark.parametrize("print_", ["good", "faint"])
@pytest.mark.parametrize("view", VIEWS)
def test_the_printed_sheet_is_read_correctly(view, print_):
    """docs/tag_sheet.pdf itself, photographed by the known camera with a ball on it, as a preview JPEG."""
    cv2, pdfium = pytest.importorskip("cv2"), pytest.importorskip("pypdfium2")
    import calib_tools
    dpi = 200
    page = pdfium.PdfDocument(ROOT / "docs" / "tag_sheet.pdf")[0].render(scale=dpi / 72).to_numpy()[..., 0].copy()
    if print_ == "faint":                                           # a dying cartridge, as on Dec 30: light grey, fading, streaks
        rng = np.random.default_rng(3)
        ink = np.repeat(np.clip(rng.normal(0.28, 0.25, page.shape[1] // 3 + 1), 0, 1), 3)[:page.shape[1]]
        page = (255 - (255 - page) * ink * np.linspace(0.5, 1, page.shape[1])).astype(np.uint8)
    m = 0.0254 / dpi
    u, v = np.meshgrid(np.arange(1280), np.arange(960))             # twice the size, then averaged down like a sensor
    ideal = np.c_[u.ravel(), v.ravel()] / 2 - 0.25 - view.centre
    n = ideal / view.f
    for _ in range(10):
        n = ideal / view.f / (1 + view.k1 * np.sum(n * n, axis=1, keepdims=True))
    ray = np.c_[n, np.ones(len(n))] @ view.R
    hit = view.C[:2] + ray[:, :2] * ((ts.TABLE_Z - view.C[2]) / ray[:, 2])[:, None]
    # Paper: right edge at -10.795 cm, bottom edge 4.2 cm behind the front of the base (64.6 mm in the arm base frame).
    col = (0.21590 / 2 - hit[:, 1]) / m - 0.5
    row = page.shape[0] - (hit[:, 0] - (0.0646 - 0.042)) / m - 0.5
    img = cv2.remap(page, col.astype(np.float32).reshape(u.shape), row.astype(np.float32).reshape(u.shape),
                    cv2.INTER_LINEAR, borderValue=150)
    img = cv2.GaussianBlur(cv2.resize(img, SIZE, interpolation=cv2.INTER_AREA), (3, 3), 0.7)
    ball = view.px(GRID[4], ts.TABLE_Z + 0.03)[0]
    cv2.circle(img, (int(ball[0]), int(ball[1])), 38, 235, -1)
    frames = []
    for s in range(6):
        noisy = np.clip(img + np.random.default_rng(s).normal(0, 4, img.shape), 0, 255).astype(np.uint8)
        noisy[:22] = 0                                              # the preview's text bar
        noisy = cv2.cvtColor(noisy, cv2.COLOR_GRAY2BGR)
        cv2.rectangle(noisy, (30, 30), (600, 440), (0, 255, 0), 3)  # the detector's box around the sheet
        cv2.drawMarker(noisy, (315, 235), (0, 255, 0), cv2.MARKER_CROSS, 18, 2)
        jpg = cv2.imencode(".jpg", noisy, [cv2.IMWRITE_JPEG_QUALITY, 75])[1]
        frames.append(cv2.imdecode(jpg, cv2.IMREAD_COLOR))
    if print_ == "faint":
        assert len(calib_tools.read_tags(cv2.cvtColor(frames[0], cv2.COLOR_BGR2GRAY))) < ts.MIN_TAGS
    cal, info = ts.calibrate(ts.combine(calib_tools.tags(frames)), SIZE, 0.0126, 0.06)
    assert cal.validated and len(info["used"]) >= 9
    assert item_error_mm(cal, view) < 3


def test_no_sheet_and_a_different_sheet_give_nothing():
    cv2 = pytest.importorskip("cv2")
    import calib_tools
    rng = np.random.default_rng(0)
    blank = np.clip(rng.normal(180, 8, (480, 640, 3)), 0, 255).astype(np.uint8)
    assert calib_tools.tags([blank] * 3) == [{}] * 3
    page = np.full((480, 640), 230, np.uint8)                       # real tags, but not where the sheet has them
    for n, i in enumerate((0, 16, 7, 9, 3, 12)):
        y, x = 60 + 200 * (n // 3), 60 + 190 * (n % 3)
        page[y:y + 80, x:x + 80] = cv2.aruco.generateImageMarker(calib_tools.TAG_DICT, i, 80)
    seen = calib_tools.tags([cv2.cvtColor(page, cv2.COLOR_GRAY2BGR)] * 3)
    with pytest.raises(ts.TagError):
        ts.calibrate(ts.combine(seen), SIZE, 0.0126, 0.06)
