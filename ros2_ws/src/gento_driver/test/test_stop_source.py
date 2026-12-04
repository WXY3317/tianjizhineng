"""Stop provenance must preserve immediate latching even if graph lookup fails."""
import ast
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
# Load just these callbacks so provenance checks can run without a ROS runtime.
source = Path(__file__).resolve().parents[1] / 'gento_driver' / 'node.py'
module = ast.parse(source.read_text())
bridge = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'Bridge')
methods = [node for node in bridge.body if isinstance(node, ast.FunctionDef)
           and node.name in ('receive_stop', 'cancel_goal')]
namespace = {'json': json, 'CancelResponse': SimpleNamespace(ACCEPT=True)}
exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), namespace)
Bridge = SimpleNamespace(**{node.name: namespace[node.name] for node in methods})


@pytest.mark.parametrize('lookup_fails', [False, True])
def test_stop_records_gid_and_latches_before_graph_lookup(lookup_fails):
    event = threading.Event()
    logger = Mock()
    def publishers(topic):
        assert event.is_set()
        assert topic == '/gento_driver/stop'
        if lookup_fails:
            raise RuntimeError('graph unavailable')
        return [SimpleNamespace(endpoint_gid=[1, 2, 3], node_namespace='/', node_name='gento_feedback'),
                SimpleNamespace(endpoint_gid=[4], node_namespace='/', node_name='other')]
    node = SimpleNamespace(stop_event=event, get_publishers_info_by_topic=publishers,
                           get_logger=lambda: logger)
    Bridge.receive_stop(node, None, SimpleNamespace(publisher_gid=[1, 2, 3]))
    source = json.loads(logger.warning.call_args.args[0].split(': ', 1)[1])
    assert source['publisher_gid'] == '010203'
    assert source['nodes'] == ([] if lookup_fails else ['/gento_feedback'])
    assert ('lookup_error' in source) == lookup_fails
    assert event.is_set()


def test_cancel_records_task_and_latches():
    logger = Mock()
    node = SimpleNamespace(stop_event=threading.Event(), get_logger=lambda: logger)
    Bridge.cancel_goal(node, SimpleNamespace(request=SimpleNamespace(task_id='task-1')))
    assert node.stop_event.is_set()
    source = json.loads(logger.warning.call_args.args[0].split(': ', 1)[1])
    assert source == {'kind': 'action_cancel', 'task_id': 'task-1'}
