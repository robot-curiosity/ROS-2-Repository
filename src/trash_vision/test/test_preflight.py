import argparse
import math
import os

import pytest
import yaml

from trash_vision import preflight as pf
from trash_vision import preflight_logic as pl

PKG = os.path.join(os.path.dirname(__file__), '..')
REPO = os.path.join(PKG, '..', '..')

HEADER = ('| Added | Change (PR) | What to test on the robot | Result |\n'
          '|---|---|---|---|\n')


def shipped():
    with open(os.path.join(PKG, 'config', 'robot.yaml')) as f:
        return yaml.safe_load(f)


def ready_config(tmp_path):
    cfg = shipped()
    cfg['drive']['ros__parameters'].update(
        pwm_pins=[12, 13], dir_pins=[5, 6], enc_a_pins=[17, 22],
        enc_b_pins=[27, 23], ticks_per_rev=1300.0, wheel_radius_m=0.06,
        track_width_m=0.48)
    sonar = cfg['ultrasonic']['ros__parameters']
    sonar['trig_pins'] = [4, 7, 8, 9, 10, 11, 16, 18]
    sonar['echo_pins'] = [19, 20, 21, 24, 25, 26, 2, 3]
    cfg['arm']['ros__parameters']['port'] = '/dev/ttyACM0'
    cfg['rig']['ros__parameters'].update(
        camera_height_m=0.4, camera_pose_measured=True,
        trial_log_dir=str(tmp_path / 'rig_logs'))
    cfg['behavior']['ros__parameters']['trial_log_dir'] = str(
        tmp_path / 'logs')
    return cfg


def row(change, result=''):
    return '| 2026-11-24 | %s | steps | %s |\n' % (change, result)


def sample_rows(result='PASS 2026-12-12: ok'):
    names = ['[agent] Review pass 2: encoder sign and ticks at speed',
             '[agent] Review pass 2: motor pins when the node stops',
             '[agent] Review summary: stopping distance (item 37)',
             '[agent] Review summary: dead sonar (item 37)',
             '[agent] Arm safety: dry run (item 45)',
             '[agent] Rig: dry-run plan (item 46)',
             '[agent] Review pass 3: first pick path (item 35)']
    return HEADER + ''.join(row(n, result) for n in names)


def args(target, **kw):
    base = dict(target=target, wait=0.1, aspect_tolerance=0.10,
                skip_sonar=False, skip_camera=False)
    base.update(kw)
    return argparse.Namespace(**base)


def all_sonars(names, wait):
    return {n: [1.2, float('inf')] for n in names}


def frames_16x9(source, count, wait):
    return [(1280, 720)] * 3


# --- config ---

def test_shipped_config_is_not_ready_for_either_target():
    for target in pl.TARGETS:
        reasons = pl.config_reasons(shipped(), target)
        assert reasons
    rig = pl.config_reasons(shipped(), 'rig')
    assert any('camera_pose_measured' in r for r in rig)
    robot = pl.config_reasons(shipped(), 'robot')
    assert any('config drive: not filled in' in r for r in robot)


def test_filled_config_has_no_config_reasons(tmp_path):
    cfg = ready_config(tmp_path)
    assert pl.config_reasons(cfg, 'rig') == []
    assert pl.config_reasons(cfg, 'robot') == []


def test_bring_up_only_sonar_settings_block_robot(tmp_path):
    cfg = ready_config(tmp_path)
    cfg['behavior']['ros__parameters']['safety_required_sonars'] = ['']
    cfg['behavior']['ros__parameters']['safety_require_sonars'] = False
    reasons = pl.config_reasons(cfg, 'robot')
    assert any('safety_required_sonars is empty' in r for r in reasons)
    assert any('safety_require_sonars is false' in r for r in reasons)


def test_unknown_target_rejected():
    with pytest.raises(ValueError):
        pl.config_reasons({}, 'boat')


# --- hardware test rows ---

def test_all_pass_rows_give_no_reasons():
    for target in pl.TARGETS:
        assert pl.hardware_test_reasons(sample_rows(), target) == []


def test_not_run_fail_and_missing_rows_are_reasons():
    text = sample_rows('')
    reasons = pl.hardware_test_reasons(text, 'robot')
    assert len(reasons) == 4
    assert all('not run' in r for r in reasons)
    text = sample_rows().replace(
        'motor pins when the node stops | steps | PASS',
        'motor pins when the node stops | steps | FAIL')
    reasons = pl.hardware_test_reasons(text, 'robot')
    assert reasons == ['hardware test 2 "motor pins on kill": FAIL']
    reasons = pl.hardware_test_reasons(HEADER, 'rig')
    assert len(reasons) == 3
    assert all('row not found' in r for r in reasons)


def test_notes_without_verdict_are_not_pass():
    text = sample_rows('ran it, looked fine')
    assert all('no PASS' in r
               for r in pl.hardware_test_reasons(text, 'rig'))


def test_real_hardware_tests_file_has_every_safety_row():
    path = os.path.join(REPO, 'docs', 'HARDWARE_TESTS.md')
    if not os.path.isfile(path):
        pytest.skip('repo docs not next to the package')
    with open(path, encoding='utf-8') as f:
        text = f.read()
    for target in pl.TARGETS:
        assert not any('row not found' in r
                       for r in pl.hardware_test_reasons(text, target))


# --- sonar ---

def test_expected_sonars_skips_unused(tmp_path):
    cfg = ready_config(tmp_path)
    p = cfg['ultrasonic']['ros__parameters']
    p['trig_pins'][2] = -1
    p['echo_pins'][2] = -1
    names = pl.expected_sonars(cfg)
    assert 'rear_1' not in names and len(names) == 7


def test_sonar_reasons():
    expected = ['front_1', 'front_2', 'left_1']
    readings = {'front_1': [0.5], 'front_2': [0.0, float('nan')],
                'left_1': []}
    reasons = pl.sonar_reasons(readings, expected, ['front_1', 'rear_1'])
    assert 'sonar rear_1: required by behavior but not configured' in reasons
    assert 'sonar front_2: only faulty readings (0.0/NaN)' in reasons
    assert 'sonar left_1: no reading' in reasons
    assert len(reasons) == 3
    assert pl.sonar_reasons({'front_1': [float('inf')]}, ['front_1']) == []
    assert pl.sonar_reasons({}, []) == ['sonar: no sonar configured']


# --- camera ---

def test_expected_aspect_matches_cad_fovs_to_16_by_9():
    assert abs(pl.expected_aspect(66.0, 41.0) - 16 / 9.0) / (16 / 9.0) < 0.05
    assert math.isclose(pl.expected_aspect(60.0, 60.0), 1.0)


def test_camera_reasons():
    assert pl.camera_reasons([(1280, 720)], 66.0, 41.0) == []
    assert pl.camera_reasons([], 66.0, 41.0) == [
        'camera: no frames from camera_source']
    reasons = pl.camera_reasons([(640, 480)], 66.0, 41.0)
    assert len(reasons) == 1 and 'aspect 1.33' in reasons[0]
    assert pl.camera_reasons([(640, 480)], 66.0, 41.0, tolerance=0.5) == []


# --- log folder ---

def test_log_folder(tmp_path):
    folder = tmp_path / 'new' / 'logs'
    assert pl.log_dir_reasons(str(folder)) == []
    assert folder.is_dir() and list(folder.iterdir()) == []
    assert pl.log_dir_reasons('') != []
    blocker = tmp_path / 'file'
    blocker.write_text('x')
    assert 'not writable' in pl.log_dir_reasons(str(blocker / 'sub'))[0]


def test_log_dir_per_target(tmp_path):
    cfg = ready_config(tmp_path)
    assert pl.log_dir(cfg, 'rig').endswith('rig_logs')
    assert pl.log_dir(cfg, 'robot').endswith('logs')
    assert pl.log_dir({}, 'robot') == '~/curiosity_trials'


# --- whole run ---

def test_ready_when_everything_passes(tmp_path):
    cfg = ready_config(tmp_path)
    for target in pl.TARGETS:
        sections = pf.run_checks(args(target), cfg, sample_rows(),
                                 all_sonars, frames_16x9)
        assert pl.verdict(sections) == pl.READY, sections
        report = pl.format_report(target, sections)
        assert report.splitlines()[-1] == 'READY'
    sections = pf.run_checks(args('rig'), cfg, sample_rows(), all_sonars,
                             frames_16x9)
    names = [n for n, _ in sections]
    assert 'sonar' not in names


def test_skips_missing_tests_and_errors_are_not_ready(tmp_path):
    cfg = ready_config(tmp_path)
    sections = pf.run_checks(args('robot', skip_sonar=True), cfg, None,
                             all_sonars, frames_16x9)
    report = pl.format_report('robot', sections)
    assert report.splitlines()[-1] == 'NOT READY'
    assert 'sonar: skipped' in report
    assert 'HARDWARE_TESTS.md not found' in report

    def broken(*a):
        raise RuntimeError('no ROS')
    sections = pf.run_checks(args('robot'), cfg, sample_rows(), broken,
                             broken)
    report = pl.format_report('robot', sections)
    assert 'could not listen (no ROS)' in report
    assert 'could not open (no ROS)' in report
    assert pl.verdict(sections) == pl.NOT_READY


def test_find_tests_file(tmp_path):
    docs = tmp_path / 'docs'
    docs.mkdir()
    (docs / 'HARDWARE_TESTS.md').write_text(HEADER)
    deep = tmp_path / 'a' / 'b'
    deep.mkdir(parents=True)
    assert pl.find_tests_file([str(deep)]) == str(docs / 'HARDWARE_TESTS.md')


def test_main_exit_code_on_shipped_config(tmp_path, capsys, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    path = os.path.join(PKG, 'config', 'robot.yaml')
    code = pf.main(['rig', '--config', path, '--tests',
                    str(tmp_path / 'missing.md'), '--skip-camera'])
    out = capsys.readouterr().out
    assert code == 1
    assert out.strip().splitlines()[-1] == 'NOT READY'
