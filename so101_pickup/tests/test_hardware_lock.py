"""Regression tests: the serial port must be unreachable unless BOTH unlock keys are valid.

serial.Serial is replaced by a recorder in every test, so no test can touch hardware even
if the lock is broken.
"""
import json
import re
import time
import tomllib
from pathlib import Path

import pytest
import serial

from so101_pickup import feetech as ft
from so101_pickup import hardware_lock as hl

ROOT = Path(__file__).resolve().parents[1]
PORT = "/dev/ttyFAKE_FOR_TESTS"


@pytest.fixture
def opened(monkeypatch):
    calls = []

    class FakeSerial:
        def __init__(self, port, **kw):
            calls.append(port)

        def close(self):
            pass

    monkeypatch.setattr(serial, "Serial", FakeSerial)
    return calls


@pytest.fixture
def keys(monkeypatch, tmp_path):
    """Point the lock at temp files; returns a function that writes the two keys."""
    cfg, tok = tmp_path / "settings.toml", tmp_path / "unlock.json"
    monkeypatch.setattr(hl, "LOCK_CONFIG", cfg)
    monkeypatch.setattr(hl, "UNLOCK_FILE", tok)

    def write(config='[hardware_lock]\nservo_bus_enabled = true\n', token="valid"):
        if config is not None:
            cfg.write_text(config)
        if token == "valid":
            token = {"port": PORT, "expires_unix": time.time() + 600, "operator": "test"}
        if token is not None:
            tok.write_text(token if isinstance(token, str) else json.dumps(token))
    return write


def assert_locked(opened, tmp_path, match=None):
    with pytest.raises(hl.HardwareLocked, match=match):
        ft.FeetechBus(PORT, lock_dir=str(tmp_path))
    assert opened == []


def test_repository_as_shipped_is_locked(opened, tmp_path):
    """Uses the REAL settings.toml and the REAL unlock path."""
    assert_locked(opened, tmp_path)


def test_shipped_settings_have_every_gate_false():
    cfg = tomllib.loads((ROOT / "config" / "settings.toml").read_text())
    assert cfg["hardware_lock"]["servo_bus_enabled"] is False
    assert cfg["physical"] == {"arm_base_secured": False, "joint_mapping_verified": False,
                               "joint_limits_verified": False, "movement_space_clear": False}


def test_opens_only_with_both_keys(opened, keys, tmp_path):
    keys()
    ft.FeetechBus(PORT, lock_dir=str(tmp_path)).close()
    assert opened == [PORT]


@pytest.mark.parametrize("config", [
    None, "", "not [valid toml", "[hardware_lock]\n",
    "[hardware_lock]\nservo_bus_enabled = false\n",
    '[hardware_lock]\nservo_bus_enabled = "true"\n',
    "[hardware_lock]\nservo_bus_enabled = 1\n",
    "hardware_lock = true\n",
])
def test_bad_or_missing_config_key_stays_locked(opened, keys, tmp_path, config):
    keys(config=config)
    assert_locked(opened, tmp_path)


@pytest.mark.parametrize("token", [
    None, "", "{", "[]", "null",
    {"port": PORT, "operator": "x"},
    {"port": PORT, "expires_unix": 1.0, "operator": "x"},
    {"port": PORT, "expires_unix": time.time() + 10 * 86400, "operator": "x"},
    {"port": PORT, "expires_unix": True, "operator": "x"},
    {"port": PORT, "expires_unix": "9999999999", "operator": "x"},
    '{"port": "%s", "expires_unix": NaN, "operator": "x"}' % PORT,
    {"port": "/dev/ttyOTHER", "expires_unix": time.time() + 60, "operator": "x"},
    {"port": PORT, "expires_unix": time.time() + 60, "operator": " "},
])
def test_bad_or_missing_unlock_file_stays_locked(opened, keys, tmp_path, token):
    keys(token=token)
    assert_locked(opened, tmp_path)


def test_unexpected_error_inside_the_check_stays_locked(opened, keys, tmp_path, monkeypatch):
    keys()
    monkeypatch.setattr(hl.time, "time", lambda: 1 / 0)
    assert_locked(opened, tmp_path)


def test_env_config_override_cannot_unlock(opened, monkeypatch, tmp_path):
    other = tmp_path / "other.toml"
    other.write_text("[hardware_lock]\nservo_bus_enabled = true\n")
    monkeypatch.setenv("SO101_CONFIG", str(other))
    assert_locked(opened, tmp_path)


def test_locked_attempt_leaves_no_bus_ownership_file(opened, tmp_path):
    assert_locked(opened, tmp_path)
    assert list(tmp_path.iterdir()) == []


def test_feetech_is_the_only_module_that_can_open_a_serial_port():
    pat = re.compile(r"^\s*(import serial|from serial)|/dev/tty(ACM|USB)", re.M)
    users = {str(p.relative_to(ROOT)) for d in ("so101_pickup", "scripts", "vision")
             for p in (ROOT / d).rglob("*") if p.suffix in (".py", ".sh") and pat.search(p.read_text())}
    assert users == {"so101_pickup/feetech.py"}


def test_serial_library_is_not_even_loaded_while_locked():
    import subprocess
    import sys
    code = ("import sys; from so101_pickup import feetech, arm_io\n"
            "try: feetech.FeetechBus('/dev/ttyFAKE')\nexcept Exception as e: print(type(e).__name__)\n"
            "print('serial' in sys.modules)")
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert out.split() == ["HardwareLocked", "False"]
