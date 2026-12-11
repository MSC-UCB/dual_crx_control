"""Run folders: <root>/<YYYYmmdd_HHMMSS>_<label>/, sortable by time."""
from datetime import datetime
from pathlib import Path

from dual_crx_control import runs
from dual_crx_control.analysis.motion_recording import JointRecording


def test_default_root_is_package_runs(monkeypatch):
    monkeypatch.delenv(runs.RUNS_DIR_ENV, raising=False)
    root = runs.runs_root()
    assert root.name == 'runs' and (root.parent / 'package.xml').is_file()


def test_names_sort_by_time_and_do_not_collide(tmp_path, monkeypatch):
    monkeypatch.setenv(runs.RUNS_DIR_ENV, str(tmp_path))
    first = runs.new_run_dir('joint sine/left', now=datetime(2026, 12, 11, 9, 5, 7))
    again = runs.new_run_dir('joint sine/left', now=datetime(2026, 12, 11, 9, 5, 7))
    later = runs.new_run_dir('a', now=datetime(2026, 12, 11, 10, 0, 0))
    assert first == tmp_path / '20261211_090507_joint_sine_left'
    assert again.name == '20261211_090507_joint_sine_left_2'
    assert sorted(p.name for p in tmp_path.iterdir())[-1] == later.name
    assert runs.new_run_dir('', parent=tmp_path / 'explicit').parent == tmp_path / 'explicit'


def test_joint_recording_defaults_to_runs(tmp_path, monkeypatch):
    monkeypatch.setenv(runs.RUNS_DIR_ENV, str(tmp_path))
    recording = JointRecording(label='joint_sine')
    recording.stream.close()
    assert recording.output.parent == tmp_path
    assert recording.output.name.endswith('_joint_sine')
    assert (recording.output / 'joints.csv').is_file()
    explicit = JointRecording(tmp_path / 'other', label='x')
    explicit.stream.close()
    assert explicit.output.parent == Path(tmp_path / 'other').resolve()
