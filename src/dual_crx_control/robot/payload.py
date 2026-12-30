"""Pre-launch payload check: verify the controller's payload schedule before ROS selects it.

The FANUC driver selects ``payload_schedule`` on every connect (also with
read_only), overriding the pendant. If someone renumbers or edits schedules on
the controller, ROS would silently select the wrong payload. This module reads
the schedule over RMI (read-only: FRC_Connect_STMO, FRC_ReadVariable,
FRC_Disconnect) and compares it with config/payload.yaml before the driver starts.

The driver's own payload getters are unsupported by these controllers
("Unknown" command), and its FRC_ReadVariable parser rejects every reply: the
replies lack the ``VariableType`` field it requires, and contain numbers such as
``-.231``. This client needs no ``VariableType`` and normalizes those numbers.
"""

import json
import math
import re
import socket
import time
from pathlib import Path

import yaml

RMI_PORT = 16001
FIELDS = ('$PAYLOAD', '$PAYLOAD_X', '$PAYLOAD_Y', '$PAYLOAD_Z')  # kg, cm, cm, cm
SCAN_SCHEDULES = range(1, 11)
WAIT_FOR_COMMAND_DONE = 2556955  # RMI: still executing an earlier command, e.g. the abort of a driver that just exited
BUSY_TIMEOUT_S, BUSY_RETRY_S = 15., .2


def require_controller_address(side: str, address: str) -> str:
    address = address.strip()
    if not address:
        raise ValueError(
            f"Set CRX_{side.upper()}_ROBOT_IP or supply the {side} controller address explicitly."
        )
    return address


def payload_config_path():
    source = Path(__file__).resolve().parents[3] / 'config' / 'payload.yaml'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('dual_crx_control')) / 'config' / 'payload.yaml'


def _number(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{what} must be a finite number')
    return float(value)


def load_payload_config(path=None):
    """Return {'left': {...}, 'right': {...}, 'tolerance': {...}}; reject malformed data."""
    path = payload_config_path() if path is None else Path(path)
    with path.open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or set(data) != {'left', 'right', 'tolerance'}:
        raise ValueError(f'{path}: expected exactly left, right and tolerance')
    config = {}
    for side in ('left', 'right'):
        arm = data[side]
        if not isinstance(arm, dict) or set(arm) != {'schedule', 'mass_kg', 'cg_cm'}:
            raise ValueError(f'{path}: {side} needs exactly schedule, mass_kg, cg_cm')
        schedule = arm['schedule']
        if isinstance(schedule, bool) or not isinstance(schedule, int) or not 1 <= schedule <= 10:
            raise ValueError(f'{path}: {side}.schedule must be an integer 1..10')
        cg = arm['cg_cm']
        if not isinstance(cg, list) or len(cg) != 3:
            raise ValueError(f'{path}: {side}.cg_cm must be [x, y, z]')
        config[side] = {
            'schedule': schedule,
            'mass_kg': _number(arm['mass_kg'], f'{path}: {side}.mass_kg'),
            'cg_cm': [_number(v, f'{path}: {side}.cg_cm') for v in cg],
        }
    tol = data['tolerance']
    if not isinstance(tol, dict) or set(tol) != {'mass_kg', 'cg_cm'}:
        raise ValueError(f'{path}: tolerance needs exactly mass_kg and cg_cm')
    config['tolerance'] = {k: _number(tol[k], f'{path}: tolerance.{k}') for k in ('mass_kg', 'cg_cm')}
    if any(v <= 0 for v in config['tolerance'].values()):
        raise ValueError(f'{path}: tolerances must be positive')
    return config


def _parse_reply(line):
    # FANUC writes numbers like "-.231" / ".078", which strict JSON rejects.
    fixed = re.sub(r'(?<=[:\s\[,])(-?)\.(\d)', r'\g<1>0.\2', line)
    return json.loads(fixed)


class RMIReader:
    """Minimal read-only RMI session. Use as a context manager; always disconnects."""

    def __init__(self, ip, port=RMI_PORT, timeout=3.0):
        self.ip, self.port, self.timeout = ip, port, timeout
        self.sock = None
        self.buffer = b''

    def __enter__(self):
        try:
            with socket.create_connection((self.ip, self.port), timeout=self.timeout) as first:
                self.sock = first
                reply = self._request({'Communication': 'FRC_Connect_STMO'}, 'Communication')
            self.sock = None
            if reply.get('ErrorID', 0) != 0:
                raise RuntimeError(f'RMI connect to {self.ip} refused (ErrorID {reply["ErrorID"]}); '
                                   'is another RMI client (a ROS launch) already connected?')
            self.buffer = b''
            self.sock = socket.create_connection((self.ip, int(reply['PortNumber'])), timeout=self.timeout)
        except OSError as exc:
            raise RuntimeError(f'RMI connect to {self.ip}:{self.port} failed: {exc}') from exc
        return self

    def __exit__(self, *exc):
        if self.sock is not None:
            try:
                self._request({'Communication': 'FRC_Disconnect'}, 'Communication')
            except (OSError, RuntimeError, ValueError):
                pass
            finally:
                self.sock.close()
                self.sock = None
        return False

    def _request(self, packet, key):
        self.sock.sendall((json.dumps(packet) + '\r\n').encode())
        while True:
            while b'\r\n' not in self.buffer:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise RuntimeError(f'RMI connection to {self.ip} closed')
                self.buffer += chunk
            line, self.buffer = self.buffer.split(b'\r\n', 1)
            reply = _parse_reply(line.decode())
            if reply.get(key) == packet[key] or reply.get(key) == 'Unknown':
                return reply

    def read_variable(self, name):
        deadline = time.monotonic() + BUSY_TIMEOUT_S
        while True:
            reply = self._request({'Command': 'FRC_ReadVariable', 'VariableName': name}, 'Command')
            if reply.get('ErrorID') != WAIT_FOR_COMMAND_DONE or time.monotonic() >= deadline:
                break
            time.sleep(BUSY_RETRY_S)
        if reply.get('ErrorID', 0) != 0 or reply.get('Command') != 'FRC_ReadVariable':
            raise RuntimeError(f'{self.ip}: reading {name} failed: {reply}')
        return float(reply['VariableValue'])

    def read_schedule(self, number):
        values = [self.read_variable(f'$PLST_GRP1[{number}].{f}') for f in FIELDS]
        return {'mass_kg': values[0], 'cg_cm': values[1:]}


def matches(actual, expected, tolerance):
    return (abs(actual['mass_kg'] - expected['mass_kg']) <= tolerance['mass_kg']
            and all(abs(a - e) <= tolerance['cg_cm'] for a, e in zip(actual['cg_cm'], expected['cg_cm'])))


def _fmt(p):
    return f"{p['mass_kg']:.3f} kg, CG ({', '.join(f'{v:.3f}' for v in p['cg_cm'])}) cm"


def check_arm(reader, side, schedule, expected, tolerance):
    """Return None when the schedule matches, otherwise a multi-line error report."""
    actual = reader.read_schedule(schedule)
    if matches(actual, expected, tolerance):
        return None
    lines = [f'{side}: payload schedule {schedule} on {reader.ip} does not match config/payload.yaml',
             f'  expected: {_fmt(expected)}', f'  actual:   {_fmt(actual)}', '  controller schedules:']
    found = []
    for number in SCAN_SCHEDULES:
        p = actual if number == schedule else reader.read_schedule(number)
        ok = matches(p, expected, tolerance)
        found += [number] if ok else []
        lines.append(f'    {number:2d}: {_fmt(p)}{"  <- matches expected" if ok else ""}')
    if found:
        lines.append(f'  The expected payload is in schedule(s) {found}. If that move was intended, '
                     f'launch with payload_schedule:={found[0]} or update config/payload.yaml.')
    else:
        lines.append('  No schedule matches. Check the pendant payload setup before running.')
    return '\n'.join(lines)


def verify(arms, config, schedule_override=None, reader_factory=RMIReader):
    """Check each (side, ip). Raise RuntimeError with a report if any arm mismatches."""
    errors = []
    for side, ip in arms:
        schedule = schedule_override or config[side]['schedule']
        try:
            with reader_factory(ip) as reader:
                error = check_arm(reader, side, schedule, config[side], config['tolerance'])
        except OSError as exc:
            raise RuntimeError(f'Payload check: RMI I/O with {side} ({ip}) failed: {exc}') from exc
        if error:
            errors.append(error)
    if errors:
        raise RuntimeError('Payload check failed; the driver was not started.\n' + '\n'.join(errors))


def launch_payload(arms, mock, check, schedule_text, reader_factory=RMIReader):
    """Launch helper: resolve per-side schedules, run the check, return (schedules, log message).

    ``arms`` is [(side, ip), ...]; ``schedule_text`` is the payload_schedule argument
    ('' uses config/payload.yaml). Raises before any driver process exists on mismatch.
    """
    config = load_payload_config()
    override = None
    if schedule_text.strip():
        override = int(schedule_text)
        if not 1 <= override <= 10:
            raise ValueError('payload_schedule must be 1..10')
    schedules = {side: override or config[side]['schedule'] for side, _ in arms}
    summary = ', '.join(f'{side}={schedules[side]}' for side, _ in arms)
    if mock:
        return schedules, f'Payload schedule {summary} (mock: not checked)'
    if not check:
        return schedules, (f'WARNING: payload_check:=false; the driver selects schedule {summary} '
                           'without verifying its contents')
    verify(arms, config, override, reader_factory)
    return schedules, f'Payload check passed: schedule {summary} matches config/payload.yaml'
