"""Dashboard: no arm code, local only, never takes the camera, correct numbers, and a real server end to end."""
import csv
import http.client
import io
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import table_calib as tc
from so101_pickup.dashboard import core, inference, server, sources, system
from tests.synth_cam import K, SynthCam

ROOT = Path(__file__).resolve().parents[1]
DET = {"x1": 300, "y1": 200, "x2": 340, "y2": 240, "conf": .9, "cls": 0}


class FakeSource:
    kind, size, fps = "fake", (640, 480), 50.0

    def __init__(self, dets=None, fail=False):
        self.dets, self.fail, self.opens, self.closes = dets, fail, 0, 0

    def open(self):
        self.opens += 1
        if self.fail:
            raise sources.SourceError("camera is in use by rpicam-vid; not interrupting it")

    def read(self):
        time.sleep(0.02)
        return sources.Frame(b"jpeg", 640, 480, time.monotonic(), self.dets)

    def close(self):
        self.closes += 1

    def info(self):
        return {"kind": self.kind, "detail": ""}


class FakeWorker:
    state = "running"

    def __init__(self):
        self.calls = self.closed = 0

    def close(self):
        self.closed, self.state = self.closed + 1, "stopped"

    def infer(self, jpeg, masks):
        self.calls += 1
        return {"infer_ms": 5.0, "detections": [DET]}


def no_cal(tmp_path):
    return core.CalibrationView(tmp_path)


def until(cond, s=4):
    end = time.monotonic() + s
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def channel(tmp_path):
    made = []

    def make(source, **kw):
        c = core.Channel("cam", source, no_cal(tmp_path), **kw)
        made.append(c)
        c.start()
        return c
    yield make
    for c in made:
        c.stop()


# ---- safety
def test_no_arm_code_is_loaded_or_mentioned():
    code = ("import sys; from so101_pickup.dashboard import core, inference, server, sources, system\n"
            "print([m for m in sys.modules if m.split('.')[-1] in ('serial','feetech','arm_io','executor','gesture','planner','joints')])")
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert out.strip() == "[]"
    files = [*(ROOT / "so101_pickup/dashboard").rglob("*.*"), ROOT / "scripts/dashboard.py", ROOT / "vision/infer_worker.py"]
    text = "\n".join(p.read_text() for p in files if p.suffix in (".py", ".js", ".html"))
    assert not re.search(r"tty(ACM|USB)|feetech|arm_io|torque|servo_bus|unlock|cmd_vel|rclpy", text)
    assert not re.search(r"https?://(?!127\.0\.0\.1|localhost)", text)


def test_detector_container_has_no_network_or_devices():
    c = " ".join(inference.container_command("/m", 2, 640))
    assert "--network none" in c and "--cap-drop ALL" in c and "--read-only" in c
    assert not re.search(r"--device|--privileged|/dev|-p |docker\.sock", c)


def test_camera_is_not_taken_from_another_process(monkeypatch):
    monkeypatch.setattr(sources, "camera_user", lambda: "rpicam-vid")
    with pytest.raises(sources.SourceError, match="in use by rpicam-vid"):
        sources.CameraSource().open()
    with pytest.raises(sources.SourceError, match="rpicam-vid.*detector service is not answering"):
        sources.AutoSource(detector_url="http://127.0.0.1:9").open()


def test_host_names():
    assert all(server.host_ok(h) for h in ("localhost:8092", "127.0.0.1:8092", "[::1]:8092", "LOCALHOST"))
    assert not any(server.host_ok(h) for h in (None, "", "evil.com", "evil.com:8092", "localhost.evil.com", "10.0.0.8:8092"))


# ---- channel
def test_camera_opens_only_while_watched_and_is_released(channel, monkeypatch):
    monkeypatch.setattr(core, "IDLE_S", 0.3)
    src = FakeSource()
    c = channel(src)
    time.sleep(0.3)
    assert src.opens == 0
    f, fid = c.next_frame(0)
    assert f.jpeg == b"jpeg" and fid >= 1 and src.opens == 1
    assert until(lambda: src.closes == 1) and not c.opened
    c.next_frame(0)
    assert until(lambda: src.opens == 2)


def test_detector_stops_after_a_while_without_viewers(channel, monkeypatch):
    monkeypatch.setattr(core, "IDLE_S", 0.2)
    monkeypatch.setattr(core, "WORKER_IDLE_S", 0.4)
    w = FakeWorker()
    channel(FakeSource(), worker=w).next_frame(0)
    assert until(lambda: w.closed == 1)
    time.sleep(0.3)
    assert w.closed == 1


def test_failure_is_shown_and_tried_again(channel, monkeypatch):
    monkeypatch.setattr(core, "RETRY_S", 0.05)
    src = FakeSource(fail=True)
    c = channel(src)
    assert c.next_frame(0, 0.3)[0] is None
    assert "not interrupting" in c.state()["error"] and src.opens > 1


def test_detections_target_history_and_rate_limit(channel):
    seen, w = [], FakeWorker()
    c = channel(FakeSource(), worker=w, detect_fps=10, temperature=lambda: 50.0, on_result=lambda n, r: seen.append(r))
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        c.next_frame(c.frame_id)
    assert 6 <= w.calls <= 12                          # 50 FPS camera, detector held to 10
    r = c.state()["result"]
    assert r["target"] == 0 and r["stable"] and r["detections"][0]["centre"] == [320, 220]
    assert "no camera calibration" in r["detections"][0]["table"]["problem"]
    c.detect_on = False
    time.sleep(0.2)
    n = w.calls
    c.next_frame(c.frame_id)
    time.sleep(0.2)
    assert w.calls == n


def test_detector_slows_down_when_hot_or_unknown(tmp_path):
    t = {"v": 60.0}
    c = core.Channel("c", FakeSource(), no_cal(tmp_path), detect_fps=4, limits={"hot_c": 80, "hot_fps": 2}, temperature=lambda: t["v"])
    assert c.detect_limit() == 4
    for t["v"] in (80.0, None):
        assert c.detect_limit() == 2


def test_dead_detector_is_reported():
    w = inference.Worker([sys.executable, "-c", "pass"])
    with pytest.raises(RuntimeError):
        w.infer(b"x", True)
    assert w.state.startswith("failed")


def test_worker_pipe_protocol():
    code = ("import sys,struct\nwhile True:\n h=sys.stdin.buffer.read(5)\n if len(h)<5: break\n m,n=struct.unpack('>BI',h)\n"
            " d=sys.stdin.buffer.read(n)\n print('{\"infer_ms\":%d,\"detections\":[]}'%(len(d)+m),flush=True)")
    w = inference.Worker([sys.executable, "-c", code])
    assert w.infer(b"abc", True)["infer_ms"] == 4 and w.infer(b"abcd", False)["infer_ms"] == 4
    p = w.proc
    w.close()
    assert p.poll() == 0


# ---- calibration
@pytest.fixture
def cal_file(tmp_path):
    cam = SynthCam()
    g = np.array([(x, y) for x in range(120, 341, 44) for y in range(-100, 101, 50)], float)
    h = np.array([(130, -90), (320, -85), (325, 90), (135, 80), (230, 5)], float)
    cal = tc.calibrate(cam.project(g), g, cam.project(h), h, K, frame="arm_base", source="synthetic")
    cal.save(tmp_path / "cal.json")
    return tmp_path / "cal.json", cam


def test_coordinates_only_with_a_usable_calibration(cal_file, tmp_path):
    path, cam = cal_file
    u, v = cam.project(np.array([[220., 10.]]))[0]
    good = core.CalibrationView(tmp_path, path, allow_synthetic=True)
    p = good.locate(u, v, K.width, K.height)
    assert abs(p["x_mm"] - 220) < 1 and abs(p["y_mm"] - 10) < 1
    assert len(good.status(K.width, K.height)["points"]) >= 3
    assert "made for" in good.locate(u, v, 1280, 720)["problem"] and good.status(1280, 720)["points"] == []
    assert "synthetic calibration refused" in core.CalibrationView(tmp_path, path).problem
    d = json.loads(path.read_text())
    d["H"][0][0] *= 1.01
    path.write_text(json.dumps(d))
    assert "checksum" in core.CalibrationView(tmp_path, path, True).problem


def test_other_json_files_in_the_folder_are_ignored(tmp_path):
    (tmp_path / "joints.json").write_text('{"a": 1}')
    (tmp_path / "bad.json").write_text("[1")
    assert "no camera calibration" in core.CalibrationView(tmp_path).problem


# ---- numbers
def test_system_parsers():
    assert system.decode_throttled("throttled=0x80000\n") == {"raw": "0x80000", "now": [], "since_boot": ["soft temperature limit"]}
    assert system.decode_throttled("throttled=0x50005")["now"] == ["undervoltage", "throttled"]
    assert system.decode_throttled("") is None
    assert system.parse_meminfo("MemTotal: 8192000 kB\nMemAvailable: 4096000 kB")["percent"] == 50
    assert system.cpu_times("cpu  10 0 10 70 10 0 0 0 0 0\ncpu0") == (20, 100)


def test_crop_and_view_angle():
    full, crop = sources.crop_info((0, 0, 4608, 2592), (1280, 720)), sources.crop_info((768, 432, 3072, 1728), (640, 360))
    assert full["full_view"] and full["view_deg"] == {"horizontal": 66.0, "vertical": 41.0}
    assert not crop["full_view"] and crop["sensor_percent"] == 44 and crop["view_deg"]["horizontal"] < 48


def test_rate_and_rows():
    assert core.rate([0, 1, 2, 3], 3) == 1.0 and core.rate([1], 1) == 0.0 and core.rate([0, 1], 20) == 0.0
    r = {"time": 1.0, "frame_id": 7, "infer_ms": 5, "result_age_ms": 9, "width": 64, "height": 48, "detections": []}
    got = list(csv.DictReader(io.StringIO(core.to_csv(core.rows("c", r)))))
    assert len(got) == 1 and got[0]["frame_id"] == "7" and got[0]["confidence"] == ""


def test_store_paths_and_limits(tmp_path, monkeypatch):
    s = core.Store(tmp_path)
    (tmp_path / "secret.json").write_text("{}")
    for bad in ("../secret.json", "secret.json", "snapshots/../secret.json", "/etc/passwd", "snapshots/a.jpg"):
        assert s.file(bad) is None
    for t in (0, 121, float("nan")):
        with pytest.raises(ValueError):
            s.record(None, t)
    monkeypatch.setattr(core, "MIN_FREE_BYTES", 1e18)
    with pytest.raises(ValueError, match="disk"):
        s._dir("snapshots")


# ---- the real program, as started by a person
@pytest.fixture(scope="module")
def live(tmp_path_factory):
    d = tmp_path_factory.mktemp("dash")
    p = subprocess.Popen(["/usr/bin/python3", "-B", str(ROOT / "scripts/dashboard.py"), "--source", "front=synthetic", "--source",
                          "close=synthetic", "--size", "640x360", "--port", "0", "--data-dir", str(d),
                          "--dataset", str(d / "dataset"), "--filter", str(d / "filter.json")], stdout=subprocess.PIPE, text=True)
    port = int(re.search(r":(\d+)", p.stdout.readline().split("127.0.0.1", 1)[1]).group(1))
    yield port, d
    p.terminate()
    assert p.wait(10) == 0


def call(port, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    c.request(method, path, None if body is None else json.dumps(body), {"Content-Type": "application/json", **(headers or {})})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, r.headers, data


def test_listens_on_localhost_only(live):
    out = subprocess.run(["ss", "-ltnH", f"sport = :{live[0]}"], capture_output=True, text=True).stdout.split()
    assert out[3] == f"127.0.0.1:{live[0]}"


def test_page_frames_and_state(live):
    port, _ = live
    for path in ("/", "/app.js", "/style.css"):
        assert call(port, "GET", path)[0] == 200
    for cam in ("front", "close"):
        code, h, jpg = call(port, "GET", f"/api/frame?cam={cam}")
        assert code == 200 and sources.jpeg_size(jpg) == (640, 360)
        assert int(call(port, "GET", f"/api/frame?cam={cam}&after={h['X-Frame-Id']}")[1]["X-Frame-Id"]) > int(h["X-Frame-Id"])
    time.sleep(1.2)
    s = json.loads(call(port, "GET", "/api/state")[2])
    assert [c["name"] for c in s["cameras"]] == ["front", "close"]
    assert s["cameras"][0]["result"]["detections"][0]["conf"] > .5 and s["system"]["ram"]["total_mb"] > 0
    assert call(port, "GET", "/api/frame?cam=nope")[0] == 404 and call(port, "GET", "/files/..%2f..%2fetc/passwd")[0] == 404


def test_position_lookup_and_names_ad_blockers_allow(live):
    port, _ = live
    call(port, "GET", "/api/frame")
    assert "problem" in json.loads(call(port, "GET", "/api/locate?u=10.5&v=20")[2])
    assert call(port, "GET", "/api/locate?u=x&v=1")[0] == 400
    paths = re.findall(r"'(/(?:api|files)[^']*)'", (ROOT / "so101_pickup/dashboard/static/app.js").read_text())
    assert "/api/locate" in paths and not re.search("pixel|track|beacon|analytics|telemetry|collect", " ".join(paths))


def test_requests_from_other_sites_are_refused(live):
    port, d = live
    assert call(port, "GET", "/api/state", headers={"Host": "evil.com"})[0] == 403
    assert call(port, "POST", "/api/snapshot", {}, {"Origin": "http://evil.com"})[0] == 403
    assert call(port, "POST", "/api/snapshot", {}, {"Content-Type": "text/plain"})[0] == 403
    assert call(port, "POST", "/api/view", {"size": [99999, 99999]})[0] == 400
    assert call(port, "POST", "/api/view", [1])[0] == 400


def test_snapshot_recording_and_export(live):
    port, d = live
    call(port, "GET", "/api/frame")
    code, _, b = call(port, "POST", "/api/snapshot", {"note": "x"})
    f = json.loads(b)["file"]
    assert code == 200 and call(port, "GET", "/files/" + f)[2][:2] == b"\xff\xd8"
    assert (d / f).stat().st_mode & 0o077 == 0
    name = json.loads(call(port, "POST", "/api/record", {"seconds": 2})[2])["name"]
    assert call(port, "POST", "/api/record", {"seconds": 2})[0] == 400          # one at a time
    assert until(lambda: (d / "experiments" / name / "summary.json").exists(), 6)
    s = json.loads((d / "experiments" / name / "summary.json").read_text())
    assert s["frames"] >= 10 and s["measurements"]["with_detection"] == s["measurements"]["inferences"] >= 10
    assert len(list((d / "experiments" / name / "frames").glob("*.jpg"))) == s["frames"]
    table = call(port, "GET", f"/files/experiments/{name}/measurements.csv")[2].decode()
    assert len(table.splitlines()) == s["measurements"]["inferences"] + 1
    assert call(port, "GET", "/api/history.csv")[2].decode().startswith("time,camera,frame_id")
    src = sources.FolderSource(d / "experiments" / name, 50)
    src.open()
    assert (src.read().width, src.read().height) == (640, 360)


def test_view_settings_apply(live):
    port, _ = live
    assert call(port, "POST", "/api/view", {"cam": "close", "size": [640, 480], "fps": 5})[0] == 200
    assert until(lambda: sources.jpeg_size(call(port, "GET", "/api/frame?cam=close")[2]) == (640, 480))


def test_filter_controls_and_dataset_samples(live):
    port, d = live
    call(port, "GET", "/api/frame")
    time.sleep(0.5)
    s = json.loads(call(port, "GET", "/api/state")[2])
    r = s["cameras"][0]["result"]
    assert r["filter"]["raw"] >= 1 and all("accepted" in x and "reasons" in x for x in r["detections"])
    assert call(port, "POST", "/api/filter", {"min_confidence": 0.99})[0] == 200
    time.sleep(0.8)
    r = json.loads(call(port, "GET", "/api/state")[2])["cameras"][0]["result"]
    assert r["filter"]["accepted"] == 0 and r["target"] is None
    assert all("confidence" in x["reasons"] for x in r["detections"])           # rejected boxes stay visible, with a reason
    assert call(port, "POST", "/api/filter", {"min_confidence": 2})[0] == 400
    assert call(port, "POST", "/api/filter", {"enabled": {"colour": False}})[0] == 400
    assert call(port, "POST", "/api/filter", {"min_confidence": 0.45, "enabled": {"temporal": False}})[0] == 200
    assert call(port, "POST", "/api/filter/save")[0] == 200 and json.loads((d / "filter.json").read_text())["min_confidence"] == 0.45
    code, _, b = call(port, "POST", "/api/sample", {"tag": "false_positive", "note": "arm cable"})
    out = json.loads(b)
    stem = out["name"]
    assert code == 200 and (d / "dataset" / "images" / f"{stem}.jpg").exists()
    meta = json.loads((d / "dataset" / "meta" / f"{stem}.json").read_text())
    assert meta["tag"] == "false_positive" and meta["note"] == "arm cable" and "filter" in meta
    assert not (d / "dataset" / "labels").exists()             # never pre-labelled from model output
    assert call(port, "POST", "/api/sample", {"tag": "trash_maybe"})[0] == 400
    assert "accepted" in call(port, "GET", "/api/history.csv")[2].decode().splitlines()[0]


def test_repeated_stop_signals_still_shut_down(tmp_path):
    """Regression 2026-12-24: two quick SIGTERMs (e.g. `kill %1` on a `timeout` job) deadlocked a threading.Event."""
    import signal
    for _ in range(3):
        p = subprocess.Popen(["/usr/bin/python3", "-B", str(ROOT / "scripts/dashboard.py"), "--source", "synthetic", "--no-detector",
                              "--port", "0", "--data-dir", str(tmp_path), "--dataset", str(tmp_path / "ds"),
                              "--filter", str(tmp_path / "f.json")], stdout=subprocess.PIPE, text=True)
        assert "dashboard on" in p.stdout.readline()
        for _ in range(5):
            p.send_signal(signal.SIGTERM)
        assert p.wait(10) == 0
