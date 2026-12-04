from concurrent.futures import Future
import json
from types import SimpleNamespace

import pytest

from scene.car_http import CarHttpClient, CarNavigation


class Executor:
    def submit(self, fn, *args):
        future = Future()
        try:
            future.set_result(fn(*args))
        except Exception as exc:
            future.set_exception(exc)
        return future


class ScriptedCar:
    def __init__(self, responses):
        self.responses = list(responses)
        self.calls = []

    def call(self, path, body):
        self.calls.append((path, body))
        value = self.responses.pop(0)
        if isinstance(value, Exception):
            raise value
        return value


def navigation(responses):
    clock = [0.]
    ids = iter(['req-1', 'req-2', 'req-3'])
    client = ScriptedCar(responses)
    nav = CarNavigation(client, executor=Executor(), clock=lambda: clock[0], request_id=lambda: next(ids))
    nav.start('S2')
    return nav, client, clock


def exchange(nav, clock, seconds=0.):
    clock[0] += seconds
    nav.tick()
    nav.tick()


def status(state, request='req-1', station='S2'):
    return dict(requestId=request, station=station, state=state, reason='说明', error={'x': .003})


READY = dict(ready=True, stations=['S1', 'S2', 'S3', 'S4', 'S5'], currentStation='S1', reason='')


def test_goto_timeout_and_busy_keep_same_id_and_only_arrived_unlocks():
    nav, car, clock = navigation([READY, OSError('timeout'), {'result': 'busy'},
                                  {'result': 'accepted'}, status('moving'), status('canceling'), status('arrived')])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .9)
    assert len(car.calls) == 2
    exchange(nav, clock, .1)
    exchange(nav, clock, 1.)
    assert [body for path, body in car.calls if path == '/goto'] == [
        {'requestId': 'req-1', 'station': 'S2', 'armSafe': True}] * 3
    exchange(nav, clock, .49)
    assert nav.state == 'moving'
    exchange(nav, clock, .01)
    assert nav.state == 'moving'
    exchange(nav, clock, .5)
    assert nav.state == 'moving'
    exchange(nav, clock, .5)
    assert nav.state == 'arrived' and nav.error == {'x': .003}


def test_unknown_checks_ready_before_using_new_request_id():
    nav, car, clock = navigation([READY, {'result': 'accepted'}, status('unknown', station=''),
                                  READY, {'result': 'accepted'}, status('arrived', request='req-2')])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .5)
    assert nav.request_id == 'req-1' and nav.state == 'moving'
    exchange(nav, clock)
    assert nav.request_id == 'req-2'
    exchange(nav, clock)
    exchange(nav, clock, .5)
    assert nav.state == 'arrived'
    assert [p.split('?')[0] for p, _ in car.calls] == ['/ready', '/goto', '/status', '/ready', '/goto', '/status']


@pytest.mark.parametrize('state', ['failed', 'canceled'])
def test_terminal_car_failure_does_not_authorize_motion_and_explicit_retry_renews_id(state):
    nav, car, clock = navigation([READY, {'result': 'accepted'}, status(state), READY])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .5)
    assert nav.state == 'failed'
    count = len(car.calls)
    exchange(nav, clock, 10.)
    assert len(car.calls) == count
    nav.retry()
    exchange(nav, clock)
    assert nav.request_id == 'req-2' and nav.state == 'moving'


def test_same_station_queries_existing_trip_without_goto():
    nav, car, clock = navigation([READY, {'result': 'accepted'}, status('arrived'), status('arrived')])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .5)
    nav.start('S2')
    assert nav.state == 'moving'
    exchange(nav, clock)
    assert nav.state == 'arrived'
    assert sum(path == '/goto' for path, _ in car.calls) == 1
    assert nav.request_id == 'req-1'


@pytest.mark.parametrize('reply', [status('arrived', request='other'), status('arrived', station='S3'), {'state': 'bad'}])
def test_mismatched_or_invalid_status_never_unlocks(reply):
    nav, car, clock = navigation([READY, {'result': 'accepted'}, reply])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .5)
    assert nav.state == 'failed'


def test_status_transport_error_waits_then_recovers_without_resending_goto():
    nav, car, clock = navigation([READY, {'result': 'accepted'}, OSError('link lost'), status('arrived')])
    exchange(nav, clock)
    exchange(nav, clock)
    exchange(nav, clock, .5)
    assert nav.state == 'moving'
    exchange(nav, clock, .5)
    assert nav.state == 'arrived'
    assert sum(path == '/goto' for path, _ in car.calls) == 1


def test_rejected_goto_stops_until_operator_retries_same_request():
    nav, car, clock = navigation([READY, {'result': 'rejected', 'reason': '未开启'}, {'result': 'accepted'}])
    exchange(nav, clock)
    exchange(nav, clock)
    assert nav.state == 'failed'
    nav.retry()
    exchange(nav, clock)
    assert nav.state == 'moving'
    assert car.calls[-1][1]['requestId'] == 'req-1'


def test_http_wire_method_body_utf8_and_timeout(monkeypatch):
    import scene.car_http as module
    calls = []
    class Response:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def read(self, limit): return b'{"result":"accepted"}'
    def open_request(request, timeout):
        calls.append((request, timeout))
        return Response()
    monkeypatch.setattr(module, 'urlopen', open_request)
    client = CarHttpClient()
    body = dict(requestId='id-1', station='S2', armSafe=True)
    assert client.call('/goto', body) == {'result': 'accepted'}
    req, timeout = calls[-1]
    assert req.full_url == 'http://6.6.7.6:8092/goto' and req.get_method() == 'POST'
    assert json.loads(req.data.decode('utf-8')) == body and timeout == 20.
    assert req.get_header('Content-type') == 'application/json'
    client.call('/ready')
    assert calls[-1][0].get_method() == 'GET'


def test_not_ready_does_not_dispatch_and_retries_after_one_second():
    nav, car, clock = navigation([dict(READY, ready=False), READY])
    exchange(nav, clock)
    exchange(nav, clock, .9)
    assert [path for path, _ in car.calls] == ['/ready']
    exchange(nav, clock, .1)
    assert nav.phase == 'goto'


def test_unfinished_http_future_never_blocks_a_tick():
    future = SimpleNamespace(done=lambda: False, result=lambda: pytest.fail('Must not wait for unfinished HTTP'))
    executor = SimpleNamespace(submit=lambda *args: future)
    nav = CarNavigation(SimpleNamespace(call=lambda *args: None), executor=executor)
    nav.start('S1')
    nav.tick()
    nav.tick()
    assert nav.state == 'moving'


@pytest.mark.parametrize('timeout', [0., -1., float('nan')])
def test_invalid_http_timeout_rejected(timeout):
    with pytest.raises(ValueError):
        CarHttpClient(timeout=timeout)


@pytest.mark.parametrize('station', ['S1', 'S2', 'S3', 'S4', 'S5', 'S6'])
def test_station_names_use_s1_through_s6(station):
    nav = CarNavigation(ScriptedCar([]), executor=Executor())
    nav.start(station)
    assert nav.station == station


@pytest.mark.parametrize('station', ['a', 's0', 'S7'])
def test_obsolete_or_out_of_range_station_is_rejected(station):
    nav = CarNavigation(ScriptedCar([]), executor=Executor())
    with pytest.raises(ValueError):
        nav.start(station)


def test_uppercase_ready_names_are_used_exactly_for_goto_and_same_station_status():
    replies = [dict(READY, stations=['S1', 'S2', 'S3', 'S4', 'S5', 'S6']),
               {'result': 'accepted'}, status('arrived', station='S2'), status('arrived', station='S2')]
    nav, car, clock = navigation(replies)
    exchange(nav, clock)
    assert nav.station == 'S2'
    exchange(nav, clock)
    assert car.calls[-1][1]['station'] == 'S2'
    exchange(nav, clock, .5)
    nav.start('S2')
    assert nav.station == 'S2'
    exchange(nav, clock)
    assert nav.state == 'arrived'
    assert sum(path == '/goto' for path, _ in car.calls) == 1


def test_manual_takeover_waits_and_s6_dispatch_uses_advertised_uppercase():
    clock = [0.]
    ready = dict(READY, stations=['S1', 'S2', 'S3', 'S4', 'S5', 'S6'])
    car = ScriptedCar([dict(ready, ready=False, reason='操作员正在手动接管'), ready,
                       {'result': 'accepted'}])
    nav = CarNavigation(car, executor=Executor(), clock=lambda: clock[0], request_id=lambda: 's6-trip')
    nav.start('S6')
    exchange(nav, clock)
    assert nav.state == 'moving' and nav.phase == 'ready'
    assert ('not_ready', 's6-trip', '操作员正在手动接管') in nav.events
    assert all(path != '/goto' for path, _ in car.calls)
    exchange(nav, clock, 1.)
    exchange(nav, clock)
    assert car.calls[-1] == ('/goto', {'requestId': 's6-trip', 'station': 'S6', 'armSafe': True})
