"""Check the systemd auto-start files in deploy/ (parser tests)."""
import configparser
import os
import re
import shutil
import subprocess
import tempfile

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DEPLOY = os.path.join(ROOT, 'deploy')
LAUNCH = os.path.join(ROOT, 'src', 'trash_vision', 'launch', 'bringup.launch.py')


def _read(name):
    with open(os.path.join(DEPLOY, name), encoding='utf-8') as f:
        return f.read()


def _unit(name):
    parser = configparser.ConfigParser(
        strict=False, interpolation=None, delimiters=('=',))
    parser.optionxform = str
    parser.read_string(_read(name))
    return parser


def _nodes_in(script):
    return set(re.search(r'NODES="([^"]+)"', _read(script)).group(1).split())


def _launch_nodes():
    text = open(LAUNCH, encoding='utf-8').read()
    names = re.search(r"NODES = \[([^\]]+)\]", text).group(1)
    nodes = set(re.findall(r"'(\w+)'", names)) | {'behavior'}
    # The wheels start on the default backend, the Pico.
    return (nodes - {'drive'}) | {'pico_bridge'}


def test_node_unit_restarts_and_stops_gently():
    svc = _unit('curiosity-node@.service')['Service']
    assert svc['Restart'] == 'on-failure'
    assert int(svc['RestartSec']) >= 1
    # SIGINT lets the drive node zero the motors before it exits.
    assert svc['KillSignal'] == 'SIGINT'
    assert 'curiosity-run %i' in svc['ExecStart']
    assert svc['User'] == '@USER@'
    assert '@WS@' in svc['Environment']
    unit = _unit('curiosity-node@.service')
    assert unit['Unit']['PartOf'] == 'curiosity.target'
    assert unit['Install']['WantedBy'] == 'curiosity.target'


def test_target_starts_on_boot():
    assert _unit('curiosity.target')['Install']['WantedBy'] == 'multi-user.target'


def test_scripts_list_the_same_nodes_as_the_launch_file():
    expected = _launch_nodes()
    assert _nodes_in('install.sh') == expected
    assert _nodes_in('uninstall.sh') == expected
    run = _read('curiosity-run')
    case = re.search(r'case "\$node" in\n\s+([^)]+)\)', run).group(1)
    assert set(case.split('|')) == expected


def test_behavior_always_starts_disabled():
    run = _read('curiosity-run')
    assert '-p enabled:=false' in run
    # The override comes after the params file so it wins.
    assert run.index('--params-file') < run.index('"${extra[@]}"')


def test_install_scripts_reference_existing_files_and_parse():
    install = _read('install.sh')
    for name in re.findall(r'"\$here/([\w@.-]+)"', install):
        assert os.path.exists(os.path.join(DEPLOY, name)), name
    for script in ('install.sh', 'uninstall.sh', 'curiosity-run'):
        path = os.path.join(DEPLOY, script)
        assert os.access(path, os.X_OK), script
        if shutil.which('bash'):
            subprocess.run(['bash', '-n', path], check=True)


def test_placeholders_are_all_filled_by_install():
    install = _read('install.sh')
    for name in ('curiosity-node@.service', 'curiosity-tmpfiles.conf'):
        for token in set(re.findall(r'@[A-Z]+@', _read(name))):
            assert token in install, (name, token)


def test_log_limits_set():
    assert 'SystemMaxUse' in _read('journald-curiosity.conf')
    assert re.search(r'^e @HOME@/\.ros/log .* 14d$',
                     _read('curiosity-tmpfiles.conf'), re.M)
    assert 'curiosity_trials' not in re.sub(
        r'#.*', '', _read('curiosity-tmpfiles.conf'))


@pytest.mark.skipif(shutil.which('systemd-analyze') is None,
                    reason='systemd-analyze not installed')
def test_systemd_analyze_accepts_units():
    with tempfile.TemporaryDirectory() as tmp:
        text = _read('curiosity-node@.service')
        text = text.replace('@USER@', 'root').replace('@WS@', '/tmp')
        text = text.replace('/usr/local/bin/curiosity-run', '/bin/true')
        unit = os.path.join(tmp, 'curiosity-node@drive.service')
        with open(unit, 'w', encoding='utf-8') as f:
            f.write(text)
        target = os.path.join(tmp, 'curiosity.target')
        shutil.copy(os.path.join(DEPLOY, 'curiosity.target'), target)
        result = subprocess.run(['systemd-analyze', 'verify', unit, target],
                                capture_output=True, text=True)
        # Only syntax problems matter; sandboxes lack a full systemd.
        assert 'Unknown key' not in result.stderr
        assert 'Failed to parse' not in result.stderr
