"""Payload pre-launch check against a fake RMI server; no ROS graph or hardware."""

import json
from pathlib import Path
import socket
import sys
import threading

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from dual_crx_control.robot import payload  # noqa: E402

SHARPA_L = {'mass_kg': 1.30, 'cg_cm': [0.080, -0.848, 8.944]}
OLD = {'mass_kg': 1.21, 'cg_cm': [-0.231, -1.019, 15.331]}
ZERO = {'mass_kg': 0.0, 'cg_cm': [0.0, 0.0, 0.0]}


def fanuc_number(v):
    # Controller style: fixed width, no leading zero ("-.078", "   1.300").
    return f'{v:8.3f}'.replace('0.', '.', 1) if abs(v) < 1 else f'{v:8.3f}'


class FakeRMI:
    """Port 1 answers FRC_Connect_STMO with port 2; port 2 serves FRC_ReadVariable."""

    def __init__(self, schedules, refuse_connect=False, busy_replies=0):
        self.schedules, self.refuse, self.busy_replies = schedules, refuse_connect, busy_replies
        self.log, self.disconnected, self.open_sessions = [], 0, 0
        self.main = self._listen()
        self.session = self._listen()
        self.port = self.main.getsockname()[1]
        for sock, handler in ((self.main, self._serve_main), (self.session, self._serve_session)):
            threading.Thread(target=self._accept, args=(sock, handler), daemon=True).start()

    @staticmethod
    def _listen():
        s = socket.socket()
        s.bind(('127.0.0.1', 0))
        s.listen()
        return s

    def _accept(self, sock, handler):
        while True:
            try:
                conn, _ = sock.accept()
            except OSError:
                return
            threading.Thread(target=handler, args=(conn,), daemon=True).start()

    @staticmethod
    def _lines(conn):
        buf = b''
        while True:
            chunk = conn.recv(4096)
            if not chunk:
                return
            buf += chunk
            while b'\r\n' in buf:
                line, buf = buf.split(b'\r\n', 1)
                yield json.loads(line)

    def _serve_main(self, conn):
        with conn:
            for msg in self._lines(conn):
                self.log.append(msg)
                if self.refuse:
                    reply = {'Communication': 'FRC_Connect_STMO', 'ErrorID': 2556954}
                else:
                    reply = {'Communication': 'FRC_Connect_STMO', 'ErrorID': 0,
                             'PortNumber': self.session.getsockname()[1]}
                conn.sendall((json.dumps(reply) + '\r\n').encode())

    def _serve_session(self, conn):
        self.open_sessions += 1
        with conn:
            for msg in self._lines(conn):
                self.log.append(msg)
                if msg.get('Communication') == 'FRC_Disconnect':
                    self.disconnected += 1
                    conn.sendall(b'{"Communication" : "FRC_Disconnect", "ErrorID" : 0}\r\n')
                    continue
                name = msg['VariableName']
                number = int(name.split('[')[1].split(']')[0])
                field = name.split('.')[1]
                p = self.schedules.get(number, ZERO)
                value = {'$PAYLOAD': p['mass_kg'], '$PAYLOAD_X': p['cg_cm'][0],
                         '$PAYLOAD_Y': p['cg_cm'][1], '$PAYLOAD_Z': p['cg_cm'][2]}[field]
                # An unrelated packet first, as the controller may interleave replies.
                conn.sendall(b'{"Command" : "FRC_GetStatus", "ErrorID" : 0}\r\n')
                if self.busy_replies > 0:   # as the controllers do right after a driver exits
                    self.busy_replies -= 1
                    conn.sendall(b'{"Command" : "FRC_ReadVariable", "ErrorID" : 2556955, "VariableName" : "", '
                                 b'"VariableType" : "INTEGER", "VariableValue" : 0}\r\n')
                    continue
                conn.sendall((f'{{"Command" : "FRC_ReadVariable", "ErrorID" : 0, "VariableName" : '
                              f'"{name}", "VariableValue" : {fanuc_number(value)}}}\r\n').encode())
        self.open_sessions -= 1

    def reader(self, ip):
        return payload.RMIReader(ip, port=self.port, timeout=2.0)


def config(**changes):
    c = payload.load_payload_config(ROOT / 'config/payload.yaml')
    c['left'].update(changes)
    return c


def test_repo_config_values():
    c = payload.load_payload_config()
    assert c['left'] == {'schedule': 2, **SHARPA_L}
    assert c['right'] == {'schedule': 2, 'mass_kg': 1.30, 'cg_cm': [-0.080, -0.850, 8.944]}


def test_parse_fanuc_numbers():
    reply = payload._parse_reply('{"VariableValue" :    -.231, "B" : .078, "C" : [ -.5, 1.0]}')
    assert reply == {'VariableValue': -0.231, 'B': 0.078, 'C': [-0.5, 1.0]}


def test_match_passes_and_always_disconnects():
    fake = FakeRMI({1: OLD, 2: SHARPA_L})
    payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)
    assert fake.log[0] == {'Communication': 'FRC_Connect_STMO'}
    assert fake.disconnected == 1
    sent = {m.get('Command') or m.get('Communication') for m in fake.log}
    assert sent == {'FRC_Connect_STMO', 'FRC_ReadVariable', 'FRC_Disconnect'}  # read-only


def test_a_busy_controller_is_asked_again(monkeypatch):
    monkeypatch.setattr(payload, 'BUSY_RETRY_S', .01)
    fake = FakeRMI({2: SHARPA_L}, busy_replies=3)
    payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)
    assert fake.busy_replies == 0
    monkeypatch.setattr(payload, 'BUSY_TIMEOUT_S', .05)
    fake = FakeRMI({2: SHARPA_L}, busy_replies=1000)
    with pytest.raises(RuntimeError, match='2556955'):   # gives up, with the controller's reply
        payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)


def test_renumbered_schedule_is_rejected_with_hint():
    fake = FakeRMI({2: OLD, 5: SHARPA_L})
    with pytest.raises(RuntimeError) as err:
        payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)
    text = str(err.value)
    assert 'driver was not started' in text and 'schedule 2' in text
    assert 'schedule(s) [5]' in text and 'payload_schedule:=5' in text
    assert fake.disconnected == 1


def test_edited_values_rejected_and_override_checked():
    fake = FakeRMI({2: {'mass_kg': 1.30, 'cg_cm': [0.080, -0.848, 10.0]}})
    with pytest.raises(RuntimeError, match='No schedule matches'):
        payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)
    fake = FakeRMI({2: OLD, 3: SHARPA_L})
    payload.verify([('left', '127.0.0.1')], config(), schedule_override=3, reader_factory=fake.reader)


def test_refused_connect_reports_other_client():
    fake = FakeRMI({}, refuse_connect=True)
    with pytest.raises(RuntimeError, match='another RMI client'):
        payload.verify([('left', '127.0.0.1')], config(), reader_factory=fake.reader)


def test_unreachable_controller_fails_closed():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    with pytest.raises(RuntimeError, match='connect'):
        payload.verify([('left', '127.0.0.1')], config(),
                       reader_factory=lambda ip: payload.RMIReader(ip, port=port, timeout=0.5))


def test_launch_helper_modes():
    never = lambda ip: pytest.fail('RMI must not be contacted')  # noqa: E731
    arms = [('right', 'r'), ('left', 'l')]
    schedules, msg = payload.launch_payload(arms, True, True, '', never)
    assert schedules == {'right': 2, 'left': 2} and 'mock' in msg
    schedules, msg = payload.launch_payload(arms, False, False, '4', never)
    assert schedules == {'right': 4, 'left': 4} and msg.startswith('WARNING')
    with pytest.raises(ValueError):
        payload.launch_payload(arms, True, True, '11', never)
    fake = FakeRMI({2: SHARPA_L})
    schedules, msg = payload.launch_payload([('left', '127.0.0.1')], False, True, '', fake.reader)
    assert schedules == {'left': 2} and 'passed' in msg and fake.disconnected == 1


@pytest.mark.parametrize('mutate', [
    lambda d: d.pop('tolerance'),
    lambda d: d['left'].update(schedule=0),
    lambda d: d['left'].update(schedule=True),
    lambda d: d['left'].update(cg_cm=[0, 0]),
    lambda d: d['right'].update(mass_kg=float('nan')),
    lambda d: d['tolerance'].update(cg_cm=0),
])
def test_malformed_config_rejected(tmp_path, mutate):
    data = yaml.safe_load((ROOT / 'config/payload.yaml').read_text())
    mutate(data)
    path = tmp_path / 'payload.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        payload.load_payload_config(path)
