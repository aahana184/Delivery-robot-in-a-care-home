"""Scenario request schedules for the request sender. No ROS imports.

Send times are seconds after delivery readiness is first granted, so paired baseline and adaptive runs get identical request timing.
"""
import json
import math
from dataclasses import dataclass
from pathlib import Path

PRIORITIES = (1, 2, 3)
SCENARIO_KEYS= frozenset({'scenario', 'requests', 'description', 'world',
                          'request_timeout_s', 'trolley_clear_after_s', 'pending'})


@dataclass(frozen=True)
class ScheduledRequest:
    request_id: str
    destination_id: str
    priority: int
    send_at_s: float


@dataclass(frozen=True)
class Scenario:
    name: str
    requests: tuple
    metadata: dict


def _request(entry, index):
    where = f'request {index}'
    if not isinstance(entry, dict):
        raise ValueError(f'{where}: expected an object') 
    missing = [k for k in ('request_id', 'destination_id', 'priority', 'send_at_s') 
                if k not in entry]
    if missing:
        raise ValueError(f'{where}: missing {", ".join(missing)}')
    request_id = entry['request_id']
    destination_id = entry['destination_id']
    priority = entry['priority']
    send_at_s = entry['send_at_s']
    if not isinstance(request_id, str) or not request_id.strip():
        raise ValueError(f'{where}: request_id must be a non-empty string')  
    if not isinstance(destination_id, str) or not destination_id.strip():
        raise ValueError(f'{where}: destination_id must be a non-empty string')
    if isinstance(priority, bool) or priority not in PRIORITIES:
        raise ValueError(f'{where}: priority must be 1, 2 or 3')
    if isinstance(send_at_s, bool) or not isinstance(send_at_s, (int, float)) \
            or not math.isfinite(send_at_s) or send_at_s < 0:
        raise ValueError(f'{where}: send_at_s must be a number of seconds >= 0')
    return ScheduledRequest(request_id, destination_id, int(priority), float(send_at_s))


def parse_scenario(data, known_destinations=None):
    if not isinstance(data, dict):
        raise ValueError('scenario must be a JSON object')
    name = data.get('scenario')
    if not isinstance(name, str) or not name.strip():
        raise ValueError('"scenario" must be a non-empty name')
    unknown_keys = sorted(set(data) - SCENARIO_KEYS)
    if unknown_keys:
        raise ValueError(f'unknown scenario key: {", ".join(unknown_keys)}')
    for key in ('request_timeout_s', 'trolley_clear_after_s'):
        if key in data:
            value = data[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be a positive number of seconds')
    for key in ('description', 'world', 'pending'):
        if key in data and (not isinstance(data[key], str) or not data[key].strip()):
            raise ValueError(f'{key} must be a non-empty string')

    entries = data.get('requests')
    if not isinstance(entries, list) or not entries:
        raise ValueError('"requests" must be a non-empty list')
    requests = [_request(entry, i) for i, entry in enumerate(entries)]   
    ids = [r.request_id for r in requests]
    duplicates = sorted({i for i in ids if ids.count(i) > 1})
    if duplicates:
        raise ValueError(f'duplicate request_id: {", ".join(duplicates)}')   
    if known_destinations is not None:
        unknown = sorted({r.destination_id for r in requests} - set(known_destinations))
        if unknown: 
            raise ValueError(f'unknown destination_id: {", ".join(unknown)}') 
    requests.sort(key=lambda r: (r.send_at_s, r.request_id))
    metadata = {k: v for k, v in data.items() if k not in ('scenario', 'requests')} 
    return Scenario(name, tuple(requests), metadata)


def load_scenario(path, known_destinations=None):
    path = Path(path)
    try:
        data = json.loads(path.read_text())
    except json.JSONDecodeError as error:
        raise ValueError(f'{path}: invalid JSON ({error})') from error
    return parse_scenario(data, known_destinations)


class RequestSchedule:
    def __init__(self, requests):
        self._requests = tuple(requests)
        self._next = 0
        self.started_at = None

    @property
    def started(self):
        return self.started_at is not None

    @property
    def done(self):
        return self._next >= len(self._requests)

    @property
    def remaining(self):
        return len(self._requests) - self._next

    def start(self, now):
        if self.started_at is None:
            self.started_at = float(now)

    def due(self,now):
        if self.started_at is None:
            return []
        elapsed = now - self.started_at
        released = []
        while not self.done and self._requests[self._next].send_at_s <= elapsed:
            released.append(self._requests[self._next])
            self._next += 1
        return released                 

    def reset(self):
        self._next = 0
        self.started_at = None

    def send_time(self, request):
        return self.started_at + request.send_at_s


class GrantTracker:
    """Remembers when each delivery grant was made and which grants were used."""

    def __init__(self):
        self._times = {}
        self._used = set()

    def record(self, run_id, ownership_id, timestamp):
        key = (run_id, ownership_id)
        timestamp = float(timestamp)
        self._times[key] = min(timestamp, self._times.get(key, timestamp))

    def time_of(self, run_id, ownership_id):
        return self._times.get((run_id, ownership_id))

    def use(self, run_id, ownership_id):
        self._used.add((run_id, ownership_id))

    def used(self, run_id, ownership_id):
        return (run_id, ownership_id) in self._used

    def forget_after(self, now):
        self._times = {key: t for key, t in self._times.items() if t <= now}

