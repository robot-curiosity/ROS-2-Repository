#!/usr/bin/env python3
"""Vision-triggered pickup gesture: host service + browser UI (http://<pi>:8091/).

  SIM (default): the servo bus is never opened. A simulated arm starts from a made-up pose
                 and limits, or from --sim-pose FILE (servo_dump.py format).
                 (LIVE: page on this machine only; from a laptop: ssh -L 8091:127.0.0.1:8091 <pi>)
  LIVE (--live): only if every [physical] gate in settings.toml is true; every gesture also
                 needs an operator click on "Approve" in the UI within approval_timeout.

The camera only decides presence. Pixel positions are never used for motion.
Cancel (UI button or Ctrl-C) stops streaming and holds the measured pose; torque is never
dropped automatically. Runs are logged to logs/gesture_runs.jsonl.

  ~/robot-arm/.venv/bin/python scripts/gesture_service.py          # sim
  ~/robot-arm/.venv/bin/python scripts/gesture_service.py --live   # physical (gated)
"""
import argparse
import json
import signal
import sys
import threading
import time
import traceback
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.arm_io import ServoIO, SimIO  # noqa: E402
from so101_pickup.config import JOINT_ORDER  # noqa: E402
from so101_pickup.executor import Executor  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.gesture import GestureError, GestureTrigger, Limits, check_hand_range, plan_gesture  # noqa: E402
from so101_pickup.sim_state import load_state  # noqa: E402
from so101_pickup.runtime import CAL_DIR, CFG, IDS, LOG_DIR, append_jsonl, vision_state  # noqa: E402

G, M, P = CFG["gesture"], CFG["motion"], CFG["physical"]
APPROVAL_TIMEOUT_S = 20.0
LIVE_SPEED_SCALE = 0.5        # same as the passed manual test (gesture_once.py run)
HOME_TOLERANCE_TICKS = 30     # live: refuse if the arm is further than this from the fixed home pose


def log(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(LOG_DIR / "gesture.log", "a") as f:
        f.write(line + "\n")


class Service:
    def __init__(self, live: bool, sim_pose: str | None = None):
        self.live = live
        self.lock = threading.Lock()
        self.trigger = GestureTrigger(G["trigger_hold_s"], G["clear_hold_s"], G["cooldown_s"],
                                      G["min_confidence"], G["max_frame_age_s"])
        self.cancel = threading.Event()
        self.approve = threading.Event()
        self.awaiting_approval = False
        self.current_leg = None
        self.last_result = None
        self.runs = 0
        self.vision = {}
        gates_ok = all(P.values())
        if live and not gates_ok:
            raise SystemExit(f"LIVE refused: physical gates not all true: {P}")
        if live:
            self.bus = FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"])
            snaps = {n: self.bus.snapshot(i) for n, i in IDS.items()}
            self.pose_source = "measured from the arm at startup"
        else:
            self.bus = None                 # sim: the bus is never opened, not even to read
            state = load_state(sim_pose)
            snaps, self.pose_source = state.snapshots, state.source
        self.limits = Limits.from_snapshots(snaps, G["limit_margin_ticks"])
        measured = {n: snaps[n]["present_position"] for n in JOINT_ORDER}
        log(f"start pose ({self.pose_source}): {measured}; limits lo {self.limits.lo} hi {self.limits.hi}")
        if live:
            self.io = ServoIO(self.bus, IDS)
        else:
            self.io = SimIO(IDS, measured, tau_s=0.06)
            self.io.engage()
        self.sim_start = measured
        self.motion = dict(M)
        self.hand_range = None
        self.home = None
        if live:
            for k in ("max_vel_deg_s", "max_accel_deg_s2", "max_jerk_deg_s3"):
                self.motion[k] = M[k] * LIVE_SPEED_SCALE
            self.hand_range = json.loads((CAL_DIR / "joint_mapping.json").read_text())["hand_verified_free_range_ticks"]
            # Fixed home = pose measured once now. Every live gesture starts and ends here, so the
            # small gravity sag after each return cannot accumulate across repeated triggers.
            self.home = measured
            log(f"LIVE home pose (fixed for this session): {self.home}")
        # Validate that a gesture can be planned from here at all, before anything triggers.
        self.preview = plan_gesture(measured, self.limits, G, self.motion)
        if self.hand_range:
            check_hand_range(self.preview, self.hand_range)
        log("gesture preview (from measured pose):\n" + self.preview.summary())

    # -- vision loop ---------------------------------------------------------------------
    def vision_loop(self):
        while True:
            try:
                st = vision_state(timeout=0.5)
                confs = [d["conf"] for d in st.get("detections", [])]
                ts = self.trigger.observe(time.time(), st.get("frame_time"), confs, st.get("error", ""))
                sel = (st.get("selection") or {}).get("detection")
                with self.lock:
                    self.vision = {"best_conf": ts.best_conf, "selected_conf": sel["conf"] if sel else None,
                                   "frame_age_s": ts.frame_age_s, "fresh": ts.fresh, "n_detections": len(confs),
                                   "error": st.get("error", "")}
            except Exception as exc:  # noqa: BLE001
                self.trigger.observe(time.time(), None, [], f"vision service unreachable: {exc}")
                with self.lock:
                    self.vision = {"error": f"vision service unreachable: {exc}", "fresh": False}
            time.sleep(0.1)

    # -- execution loop (single worker => no overlapping executions) -------------------------
    def exec_loop(self):
        while True:
            time.sleep(0.05)
            if not self.trigger.take():
                continue
            self.runs += 1
            run_id = self.runs
            self.cancel.clear()
            record = {"run": run_id, "mode": "live" if self.live else "sim"}
            try:
                if self.live:
                    self.approve.clear()
                    self.awaiting_approval = True
                    log(f"run {run_id}: TRIGGERED, waiting up to {APPROVAL_TIMEOUT_S:.0f}s for operator approval")
                    ok = self.approve.wait(APPROVAL_TIMEOUT_S)
                    self.awaiting_approval = False
                    if not ok or self.cancel.is_set():
                        record["outcome"] = "not approved; no motion"
                        log(f"run {run_id}: {record['outcome']}")
                        self.trigger.abandon()
                        self.last_result = record
                        append_jsonl("gesture_runs.jsonl", record)
                        continue
                start = self.io.read_ticks()            # always the CURRENT measured pose
                if self.live:
                    off = {n: start[n] - self.home[n] for n in JOINT_ORDER if n != "gripper"}
                    if max(abs(v) for v in off.values()) > HOME_TOLERANCE_TICKS:
                        raise GestureError(f"arm is {off} ticks from home (> {HOME_TOLERANCE_TICKS}); "
                                           "not moving. Restart the service from a checked pose.")
                    plan = plan_gesture(self.home, self.limits, G, self.motion)
                    check_hand_range(plan, self.hand_range)
                else:
                    plan = plan_gesture(start, self.limits, G, self.motion)
                record["start_ticks"] = start
                if self.live:
                    self.io.configure(M["arm_torque_limit"], M["gripper_torque_limit"], M["servo_accel"])
                    self.io.engage()                      # adopt measured positions first
                log(f"run {run_id}: executing gesture ({'LIVE' if self.live else 'SIM'})")

                def on_leg(leg, res):
                    self.current_leg = None
                    return True

                ex = Executor(self.io, None, dict(CFG, motion=self.motion), self.cancel, on_leg_done=on_leg, log=log)
                orig = ex._stream

                def stream(leg, res):
                    self.current_leg = leg.name
                    return orig(leg, res)
                ex._stream = stream
                res = ex.run(plan)
                record.update(completed=res.completed_legs, stopped_in=res.stopped_in, reason=res.reason,
                              max_tracking_err_deg=round(res.max_tracking_err_deg, 2), end_ticks=self.io.read_ticks())
                record["outcome"] = "gesture completed" if res.stopped_in is None else f"stopped: {res.reason}"
            except GestureError as exc:
                record["outcome"] = f"gesture rejected by preflight: {exc}"
            except Exception as exc:  # noqa: BLE001
                record["outcome"] = f"error: {exc}"
                log(traceback.format_exc())
                try:
                    self.io.hold()
                except Exception:  # noqa: BLE001
                    pass
            finally:
                self.current_leg = None
                self.trigger.finished() if self.trigger.state == "RUNNING" else None
            self.last_result = record
            log(f"run {run_id}: {record['outcome']}")
            append_jsonl("gesture_runs.jsonl", record)

    def status(self) -> dict:
        ts = self.trigger.last
        with self.lock:
            vis = dict(self.vision)
        ticks = self.io.read_ticks() if not self.live else None
        return {"title": "Vision-triggered pickup gesture", "mode": "LIVE" if self.live else "SIMULATION",
                "physical_arm": "commanded (gated)" if self.live else "stationary (not commanded)",
                "pose_source": self.pose_source, "physical_gates": P, "trigger": ts.__dict__ | {"state": self.trigger.state},
                "vision": vis, "current_leg": self.current_leg, "awaiting_approval": self.awaiting_approval,
                "runs": self.runs, "last_result": self.last_result,
                "sim_joints": None if ticks is None else {n: {"ticks": ticks[n], "delta": ticks[n] - self.sim_start[n]}
                                                          for n in JOINT_ORDER}}


PAGE = """<!doctype html><html><head><title>Vision-triggered pickup gesture</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:16px} .row{display:flex;gap:16px;flex-wrap:wrap}
pre{background:#222;padding:8px;min-width:380px;white-space:pre-wrap} button{font-size:18px;padding:8px 16px;margin:4px}
#cancel{background:#c22;color:#fff} #approve{background:#2a2;color:#fff;display:none} .err{color:#f66}
.bar{height:10px;background:#333;width:380px}.bar div{height:10px;background:#4a4}
</style></head><body><h2>Vision-triggered pickup gesture</h2><div id="mode"></div>
<div class="row"><img id="cam" width="640" height="480" alt="camera preview unavailable (detector service down?)"><div>
<pre id="s"></pre><div class="bar"><div id="prog" style="width:0"></div></div>
<button id="cancel" onclick="fetch('/cancel',{method:'POST'})">CANCEL / HOLD</button>
<button id="approve" onclick="fetch('/approve',{method:'POST'})">APPROVE ONE LIVE GESTURE</button>
<pre id="j"></pre></div></div>
<script>
document.getElementById('cam').src='stream.mjpg';  // same origin: proxied by this service
async function tick(){try{const j=await (await fetch('/status')).json();
document.getElementById('mode').innerHTML='<b>'+j.mode+'</b> &mdash; physical arm: '+j.physical_arm;
const v=j.vision||{},t=j.trigger;
document.getElementById('s').textContent=
'trigger: '+t.state+'  ('+t.reason+')\\n'+
'selected object confidence: '+(v.selected_conf!=null?v.selected_conf.toFixed(2):'-')+
'   best: '+(v.best_conf!=null?v.best_conf.toFixed(2):'-')+'\\n'+
'frame age: '+(v.frame_age_s!=null?(v.frame_age_s*1000).toFixed(0)+' ms':'-')+(v.fresh?'':'  [NOT FRESH]')+'\\n'+
(v.error?'ERROR: '+v.error+'\\n':'')+
'current step: '+(j.current_leg||'-')+'   runs: '+j.runs+'\\n'+
'last run: '+(j.last_result?j.last_result.outcome:'-');
document.getElementById('prog').style.width=(t.progress*100)+'%';
document.getElementById('approve').style.display=j.awaiting_approval?'inline':'none';
document.getElementById('j').textContent=(j.sim_joints?'simulated arm (ticks, delta from measured start):\\n'+
Object.entries(j.sim_joints).map(([n,x])=>n.padEnd(14)+String(x.ticks).padStart(6)+'  '+(x.delta>=0?'+':'')+x.delta).join('\\n'):'')+
'\\n\\nphysical gates: '+JSON.stringify(j.physical_gates);
}catch(e){document.getElementById('s').textContent='service unreachable: '+e}}
setInterval(tick,250);tick();</script></body></html>"""


def make_handler(svc: Service):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self._send(200, "text/html", PAGE.encode())
            if self.path == "/status":
                return self._send(200, "application/json", json.dumps(svc.status(), default=float).encode())
            if self.path == "/stream.mjpg":
                return self._proxy_stream()
            self._send(404, "text/plain", b"not found")

        def _proxy_stream(self):
            """Relay the detector's MJPEG (Pi-local 127.0.0.1:8090) through this port, so the page works
            through any single forwarded port. Read-only: never touches the arm."""
            url = f"http://127.0.0.1:{CFG['vision']['http_port']}/stream.mjpg"
            try:
                upstream = urllib.request.urlopen(url, timeout=3)
            except Exception as exc:  # noqa: BLE001
                return self._send(502, "text/plain", f"detector stream unavailable: {exc}".encode())
            try:
                self.send_response(200)
                self.send_header("Content-Type", upstream.headers.get("Content-Type",
                                                                      "multipart/x-mixed-replace; boundary=f"))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while True:
                    chunk = upstream.read1(65536)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            finally:
                upstream.close()

        def do_POST(self):
            if self.path == "/cancel":
                svc.cancel.set()
                svc.approve.clear()
                log("CANCEL requested from UI")
                return self._send(200, "text/plain", b"cancel requested")
            if self.path == "/approve":
                if svc.live and svc.awaiting_approval:
                    svc.approve.set()
                    log("operator APPROVED one live gesture")
                    return self._send(200, "text/plain", b"approved")
                return self._send(409, "text/plain", b"nothing awaiting approval")
            self._send(404, "text/plain", b"not found")

    return H


def listen_address(live: bool) -> str:
    return "127.0.0.1" if live else "0.0.0.0"


def _sigterm(*_):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGTERM, _sigterm)   # stop script: same path as Ctrl-C (cancel -> hold)
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--sim-pose", help="simulation only: start state in servo_dump.py format")
    a = ap.parse_args()
    if a.live and a.sim_pose:
        ap.error("--sim-pose cannot be used with --live")
    svc = Service(a.live, a.sim_pose)
    threading.Thread(target=svc.vision_loop, daemon=True).start()
    threading.Thread(target=svc.exec_loop, daemon=True).start()
    # The page has no login and its button approves a live move, so live is reachable from this machine only.
    srv = ThreadingHTTPServer((listen_address(svc.live), G["http_port"]), make_handler(svc))
    log(f"UI: http://{'127.0.0.1' if svc.live else '<pi-ip>'}:{G['http_port']}/  mode={'LIVE' if svc.live else 'SIM'}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        svc.cancel.set()
        time.sleep(0.3)
        if svc.live:
            log(f"exit: holding measured pose {svc.io.hold()} (torque left ON)")


if __name__ == "__main__":
    main()
