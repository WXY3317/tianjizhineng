import threading
from types import SimpleNamespace
from gento_control.node import Control


def test_entry_retry_keeps_absolute_goal_for_relative_rotation():
    calls=[];states=[]
    original=object();absolute=object()
    node=SimpleNamespace(cancel=threading.Event(),lock=threading.Lock(),busy=True,
        saved_task=None,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100)),
        status=lambda state,**kwargs:states.append(state))
    def once(kind,arm,msg,entry_retry):
        calls.append((kind,arm,msg,entry_retry))
        if entry_retry==0:
            node.saved_task=('pose',arm,absolute,'task')
            return True
        return False
    node._run_task_once=once
    Control.run_task(node,'rotate_tcp',1,original)
    assert calls==[('rotate_tcp',1,original,0),('pose',1,absolute,1)]
    assert states==['entry_replanning'] and not node.busy
