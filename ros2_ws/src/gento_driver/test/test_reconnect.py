"""Exercise production recovery callbacks without opening a ROS graph or SDK link."""
import ast
import copy
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
import uuid

import pytest


def methods(package, filename, classname, names):
    path = Path(__file__).resolve().parents[2] / package / package / filename
    tree = ast.parse(path.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == classname)
    nodes = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    scope = dict(copy=copy, threading=threading, time=time, uuid=uuid)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), scope)
    return SimpleNamespace(**{n.name: scope[n.name] for n in nodes})


@pytest.mark.parametrize('failure', [False, True])
def test_reconnect_retries_saved_absolute_target_only_after_success(failure):
    control = methods('gento_control', 'node.py', 'Control', ['reconnect'])
    target = SimpleNamespace(header=SimpleNamespace(stamp='old'), position=[1., 2.])
    saved = ('joints', 1, target, 'interrupted')
    calls, statuses = [], []
    node = SimpleNamespace(lock=threading.Lock(), busy=False, recovering=False,
        cancel=threading.Event(), saved_task=saved, connection_lost=True,
        task_id='interrupted', get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=100, to_msg=lambda: 'fresh')),
        worker=SimpleNamespace(submit=lambda fn: fn()),
        status=lambda state, **kw: statuses.append((state, kw)))
    def rpc(operation, payload=None):
        calls.append(operation)
        if failure:
            raise RuntimeError('Link failed: -2')
    node.rpc = rpc
    def run(kind, arm, message):
        calls.append('retry')
        assert (kind, arm) == ('joints', 1)
        assert message.position == target.position
        assert message.header.stamp == 'fresh'
        assert message is not target
        assert not node.recovering
        node.busy = False
    node.run_task = run
    control.reconnect(node)
    assert target.header.stamp == 'old'
    assert not node.busy
    if failure:
        assert calls == ['reconnect']
        assert node.saved_task == saved and node.connection_lost
        assert statuses[-1][0] == 'fault'
    else:
        assert calls == ['reconnect', 'snapshot', 'retry']
        assert statuses[-1][0] == 'resuming'
        assert statuses[-1][1]['retry_of'] == 'interrupted'
        assert node.task_id != 'interrupted'


def test_reconnect_stop_during_recovery_prevents_retry():
    control = methods('gento_control', 'node.py', 'Control', ['reconnect'])
    node = SimpleNamespace(lock=threading.Lock(), busy=False, recovering=False,
        cancel=threading.Event(), connection_lost=True,
        saved_task=('pose', 0, Mock(), 'old'), worker=SimpleNamespace(submit=lambda fn: fn()),
        status=Mock(), run_task=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100)))
    node.rpc = lambda *args: node.cancel.set()
    control.reconnect(node)
    node.run_task.assert_not_called()
    assert node.cancel.is_set() and not node.busy
    assert node.connection_lost


def test_submit_copies_target_and_rejects_overlap():
    control = methods('gento_control', 'node.py', 'Control', ['submit'])
    node = SimpleNamespace(lock=threading.Lock(), busy=False, cancel=threading.Event(),
        check_stamp=Mock(), status=Mock(), run_task=Mock(), worker=Mock())
    message = SimpleNamespace(position=[1., 2.])
    control.submit(node, 'body', 3, message)
    message.position[0] = 99.
    assert node.saved_task[2].position == [1., 2.]
    saved = node.saved_task
    control.submit(node, 'joints', 0, message)
    assert node.saved_task is saved
    node.worker.submit.assert_called_once()


def test_engine_reconnect_discards_old_trajectory_and_reinitializes():
    engine = methods('gento_driver', 'engine.py', 'Engine', ['reconnect'])
    calls = []
    node = SimpleNamespace(require_control=Mock(), check_cancel=Mock(), active=True,
        robot=SimpleNamespace(unlink=lambda: calls.append('unlink'), cleanup=lambda: calls.append('cleanup')),
        connect=lambda: calls.append('connect'), cartesian_rate_limits={'old': 1})
    assert engine.reconnect(node) == {'reconnected': True}
    assert calls == ['unlink', 'cleanup', 'connect']
    assert not node.active and node.cartesian_rate_limits is None


def test_interrupted_target_cannot_be_overwritten_by_new_command():
    control = methods('gento_control', 'node.py', 'Control', ['submit'])
    saved = ('joints', 1, Mock(), 'interrupted')
    node = SimpleNamespace(lock=threading.Lock(), busy=False, cancel=threading.Event(),
        check_stamp=Mock(), status=Mock(), worker=Mock(), run_task=Mock(),
        connection_lost=True, saved_task=saved)
    control.submit(node, 'body', 3, Mock())
    assert node.saved_task is saved and not node.busy
    node.worker.submit.assert_not_called()


def test_reconnect_rpc_uses_recovery_wait_and_updates_session():
    control = methods('gento_control', 'node.py', 'Control', ['rpc'])
    callback = control.rpc
    callback.__globals__.update(RECOVERY_TIMEOUT=60., json=__import__('json'),
        DriverQuery=SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw)))
    response = SimpleNamespace(success=True, session_id='new-session', result='{}')
    node = SimpleNamespace(session='old-session',
        rpc_client=Mock(), wait=Mock(return_value=response))
    node.rpc_client.wait_for_service.return_value = True
    callback(node, 'reconnect')
    request = node.rpc_client.call_async.call_args.args[0]
    assert request.operation == 'reconnect' and request.session_id == 'old-session'
    assert node.session == 'new-session'
    assert node.wait.call_args.kwargs == {'timeout': 60., 'interruptible': False}
