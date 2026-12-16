"""HTTP v1.0 car protocol, advanced by ticks without blocking ROS callbacks."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import time
from urllib.parse import urlencode, urlparse
from urllib.request import Request, urlopen
import uuid


class CarHttpClient:
    def __init__(self, base_url='http://6.6.7.6:8092', timeout=20.):
        parsed = urlparse(base_url)
        if parsed.scheme not in ('http', 'https') or not parsed.netloc or parsed.query or parsed.fragment:
            raise ValueError('Invalid car HTTP base URL')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Car HTTP timeout must be positive')
        self.base_url, self.timeout = base_url.rstrip('/'), timeout

    def call(self, path, body=None):
        data = None if body is None else json.dumps(body).encode('utf-8')
        request = Request(self.base_url + path, data=data,
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=self.timeout) as response:
            # Bound a malformed server response rather than retaining arbitrary data.
            raw = response.read(65537)
        if len(raw) > 65536:
            raise ValueError('Car HTTP response exceeds 64 KiB')
        value = json.loads(raw.decode('utf-8'))
        if not isinstance(value, dict):
            raise ValueError('Car HTTP response must be a JSON object')
        return value


class SimulatedCar:
    """Local implementation of the station protocol for scene simulation."""

    def __init__(self):
        self.trip = None

    def call(self, path, body=None):
        if path == '/ready':
            return {'ready': True, 'stations': [f'S{i}' for i in range(1, 7)]}
        if path == '/goto':
            self.trip = {'requestId': body['requestId'], 'station': body['station']}
            return {'result': 'accepted'}
        if self.trip is not None and path == '/status?' + urlencode(
                {'requestId': self.trip['requestId']}):
            return {**self.trip, 'state': 'arrived'}
        raise ValueError(f'Unknown simulated car request: {path}')


class CarNavigation:
    """One correlated trip at a time. No retry ever authorizes arm motion."""
    def __init__(self, client, executor=None, clock=time.monotonic, request_id=None):
        self.client = client
        self.executor = executor or ThreadPoolExecutor(max_workers=1, thread_name_prefix='car-http')
        self.clock = clock
        self.new_id = request_id or (lambda: uuid.uuid4().hex)
        self.future = None
        self.state = 'idle'
        self.station = None
        self.request_id = None
        self.phase = None
        self.next_due = 0.
        self.reason = ''
        self.error = None
        self.events = []
        self.renew_id = False

    def start(self, station):
        if station not in ('S1', 'S2', 'S3', 'S4', 'S5', 'S6'):
            raise ValueError('Car station must be S1 through S6')
        if self.future is not None or self.state == 'moving':
            raise ValueError('Car navigation already in progress')
        same_station = (self.state == 'arrived' and self.station is not None
                        and station.casefold() == self.station.casefold())
        if not same_station:
            self.station = station
        self.state, self.reason, self.error = 'moving', '', None
        self.phase = 'status' if same_station else 'ready'
        if not same_station:
            self.request_id = self.new_id()
        self.renew_id = False
        self.next_due = self.clock()
        self.events.append(('started', self.request_id, station))

    def retry(self):
        if self.state != 'failed':
            raise ValueError('Car retry requires a failed trip')
        self.state, self.reason = 'moving', ''
        self.next_due = self.clock()
        self.events.append(('retry', self.request_id, self.station))

    def fail(self, reason):
        self.state, self.reason = 'failed', str(reason)
        self.events.append(('failed', self.request_id, self.reason))

    def tick(self):
        if self.state != 'moving':
            return
        now = self.clock()
        if self.future is None:
            if now < self.next_due:
                return
            if self.phase == 'ready':
                path, body = '/ready', None
            elif self.phase == 'goto':
                path, body = '/goto', {'requestId': self.request_id, 'station': self.station, 'armSafe': True}
            else:
                path, body = '/status?' + urlencode({'requestId': self.request_id}), None
            self.future = self.executor.submit(self.client.call, path, body)
            return
        if not self.future.done():
            return
        future, self.future = self.future, None
        try:
            value = future.result()
            previous_reason = self.reason
            self.reason = str(value.get('reason', ''))
            if self.phase == 'ready':
                if not isinstance(value.get('ready'), bool) or not isinstance(value.get('stations'), list):
                    raise ValueError('Invalid /ready response')
                stations = value['stations']
                if not all(isinstance(station, str) for station in stations):
                    raise ValueError('Invalid /ready stations')
                if self.station not in stations:
                    matches = [station for station in stations
                               if station.casefold() == self.station.casefold()]
                    if len(matches) != 1:
                        raise ValueError(f'Car does not support an unambiguous station {self.station}')
                    # /goto is case sensitive: send exactly the spelling advertised by /ready.
                    self.station = matches[0]
                if value['ready']:
                    if self.renew_id:
                        self.request_id = self.new_id()
                        self.renew_id = False
                    self.phase = 'goto'
                    self.next_due = now
                else:
                    self.next_due = now + 1.
                    if previous_reason != self.reason:
                        self.events.append(('not_ready', self.request_id, self.reason))
            elif self.phase == 'goto':
                result = value.get('result')
                if result == 'accepted':
                    self.phase = 'status'
                    self.next_due = now + .5
                    self.events.append(('accepted', self.request_id, self.station))
                elif result == 'busy':
                    self.next_due = now + 1.
                elif result == 'rejected':
                    self.fail('Car rejected /goto: ' + self.reason)
                else:
                    raise ValueError('Invalid /goto result')
            else:
                if value.get('requestId') != self.request_id or value.get('station') != self.station:
                    # unknown need not retain a station after a car process restart.
                    if value.get('state') != 'unknown' or value.get('requestId') != self.request_id:
                        raise ValueError('Car /status requestId or station mismatch')
                state = value.get('state')
                if state == 'arrived':
                    self.state = 'arrived'
                    self.error = value.get('error')
                    self.events.append(('arrived', self.request_id, self.station))
                elif state in ('moving', 'canceling'):
                    self.next_due = now + .5
                elif state in ('failed', 'canceled'):
                    self.phase, self.renew_id = 'ready', True
                    self.fail(f'Car {state}: {self.reason}')
                elif state == 'unknown':
                    self.phase, self.renew_id = 'ready', True
                    self.next_due = now
                    self.events.append(('unknown', self.request_id, self.station))
                else:
                    raise ValueError('Invalid /status state')
        except OSError as exc:
            # In particular, an ambiguous /goto timeout retains both ID and station.
            self.reason = str(exc)
            self.next_due = now + (.5 if self.phase == 'status' else 1.)
            self.events.append(('communication_error', self.request_id, self.reason))
        except (ValueError, TypeError, KeyError) as exc:
            self.fail(exc)

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)
