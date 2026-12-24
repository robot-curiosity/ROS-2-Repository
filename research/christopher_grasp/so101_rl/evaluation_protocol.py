"""Small I/O/deadline helpers for the separate evaluation observer."""
import json,time


def evaluation_deadline(now,hard_end):
    return min(now+1800,hard_end)


def read_json_ready(path,timeout=5,pause=.05):
    deadline=time.monotonic()+timeout
    while True:
        try:
            return json.loads(path.read_text())
        except (json.JSONDecodeError,FileNotFoundError):
            if time.monotonic()>=deadline:
                raise
            time.sleep(min(pause,max(0,deadline-time.monotonic())))
