"""Opt-in: check_motion.py end to end on the mock launch (no robot).

    CHECK_MOTION_LAUNCH_TEST=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -m pytest -q test/test_check_motion_launch.py

Starts dual_arm.launch.py mock:=true in a private ROS domain, then runs the installed
check_motion.py --mock: a dry run, a small standard selection that moves to the
L pose and back, and a run interrupted with SIGINT.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest

from dual_crx_control.analysis import motion_check as mc

pytestmark = pytest.mark.skipif(os.environ.get('CHECK_MOTION_LAUNCH_TEST') != '1',
                                reason='set CHECK_MOTION_LAUNCH_TEST=1 for the mock launch run')
DOMAIN = 187
ENV = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_STATIC_PEERS='',
           OPENBLAS_NUM_THREADS='1', MPLCONFIGDIR='/tmp/dual_crx_matplotlib')


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15.)
        except subprocess.TimeoutExpired:
            pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait(timeout=5.)


@contextmanager
def mock_stack(tmp_path):
    log = tmp_path / 'launch.log'
    with log.open('w') as stream:
        process = subprocess.Popen(['ros2', 'launch', 'dual_crx_control', 'dual_arm.launch.py', 'mock:=true',
                                    'rviz:=false', 'collision_force_limit:=false', 'input_rate_hz:=100.0'],
                                   env=ENV, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 60.
        while 'Interpolation ACTIVE' not in log.read_text():
            assert process.poll() is None and time.monotonic() < deadline, log.read_text()[-3000:]
            time.sleep(.5)
        yield log
    finally:
        stop(process)


def command(tmp_path, *args):
    from ament_index_python.packages import get_package_prefix
    script = Path(get_package_prefix('dual_crx_control')) / 'lib' / 'dual_crx_control' / 'check_motion.py'
    return [str(script), '--mock', '--yes', '--output-dir', str(tmp_path / 'runs'), *args]


def check_motion(tmp_path, *args, timeout=600):
    return subprocess.run(command(tmp_path, *args), env=ENV, capture_output=True, text=True, timeout=timeout)


def suite(tmp_path):
    folders = sorted((tmp_path / 'runs').glob('*_check_motion'))
    return folders[-1], json.loads((folders[-1] / 'suite.json').read_text())


def test_check_motion_on_mock(tmp_path):
    with mock_stack(tmp_path):
        dry = check_motion(tmp_path, '--dry-run', '--tier', 'standard', timeout=60)
        assert dry.returncode == 0, dry.stdout + dry.stderr
        # 268 cases; the 4 J6 5 deg steps are excluded (issue #15).
        assert '264 case(s) to run, 4 skipped' in dry.stdout and 'table clearance' in dry.stdout
        assert not (tmp_path / 'runs').exists()

        # Left J1 and right J1 alone, then both, at the L pose: moves there and back.
        only = ['sine_5deg_4s', 'sine_5deg_1.2s', 'sine_2hz', 'step_0.5', 'step_1', 'step_2', 'step_5']
        done = check_motion(tmp_path, '--tier', 'standard', '--poses', 'l_shape', '--joints', '1',
                            '--skip', *only)
        folder, data = suite(tmp_path)
        assert done.returncode == 0, done.stdout[-4000:] + done.stderr[-2000:]
        assert [r['id'] for r in data['results']] == [
            'l_shape/left/J1/sine_1deg_4s', 'l_shape/left/J1/sine_4hz', 'l_shape/right/J1/sine_1deg_4s',
            'l_shape/right/J1/sine_4hz', 'l_shape/left+right/J1/sine_1deg_4s']
        assert all(r['executed'] and r['level'] == 'PASS' for r in data['results']), \
            [(r['id'], [c for c in r['checks'] if c['level'] != 'PASS']) for r in data['results']]
        assert [m['to'] for m in data['pose_moves']] == ['l_shape', 'default']
        assert data['verdict']['level'] == 'PASS' and data['mock'] and not data['baseline_used']
        for r in data['results']:
            assert (folder / r['report']).is_file() and r['metrics']['gain'] == pytest.approx(1., abs=.02)
            codes = {c['code']: c['level'] for c in r['checks']}
            assert codes['A2'] == codes['A3'] == 'SKIP' and codes['A1'] == codes['A4'] == 'PASS'
            if r['group'] == 'single':
                assert codes['A10'] == 'PASS'
        dual = data['results'][-1]['checks']
        assert any(c['code'] == 'R8' for c in dual)
        # Per-arm checks name their arm; checks of the whole case have none.
        assert {c['arm'] for c in dual if c['code'] == 'A8'} == {'left', 'right'}
        assert all(c['arm'] is None for c in dual if c['code'] in ('A1', 'A4'))
        assert mc.overview(data['results'])['l_shape']['arms'] == {'left': {1: 'PASS'}, 'right': {1: 'PASS'}}
        html = (folder / 'report.html').read_text()
        assert '/*__DATA__*/null' not in html and 'l_shape/left/J1/sine_1deg_4s' in html
        assert 'Result: PASS' in done.stdout

        # SIGINT during a case: the sine ramps back, the check stops and keeps its results.
        before = set((tmp_path / 'runs').glob('*_check_motion'))
        process = subprocess.Popen(command(tmp_path, '--tier', 'quick', '--joints', '1'),
                                   env=ENV, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        def first_case_running():
            # joints.csv exists from node start; run.json says 'running' once targets are sent.
            for f in set((tmp_path / 'runs').glob('*_check_motion')) - before:
                for info in (f / 'cases').glob('*/run.json'):
                    try:
                        if json.loads(info.read_text()).get('outcome') == 'running':
                            return True
                    except ValueError:      # being written
                        pass
            return False

        deadline = time.monotonic() + 60.
        while not first_case_running():
            assert process.poll() is None and time.monotonic() < deadline
            time.sleep(.1)
        time.sleep(3.)                      # 1 s hold, then inside the 8 s sine of the first case
        process.send_signal(signal.SIGINT)
        out, _ = process.communicate(timeout=60)
        assert process.returncode == 1, out
        folder, data = suite(tmp_path)
        assert data['aborted'] == 'interrupted (Ctrl+C)' and data['verdict']['level'] == 'FAIL'
        assert data['results'][0]['outcome'] == 'stopped smoothly (Ctrl+C)', (data['results'][0], out[-3000:])
