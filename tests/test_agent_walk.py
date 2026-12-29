from types import SimpleNamespace
import pytest

from client.agent_walk import AgentWalk,parse
from sim.continuous_walk import WalkTrial,ZERO
from sim.walk import Gait


def test_command_scope():
    assert parse("前进两米")==("advance",2.)
    assert parse("改为 1.5 米")==("amend",1.5)
    assert parse("再走半米")==("remaining",.5)
    assert parse("停！",True)==("cancel",None)
    assert parse("进度",True)==("status",None)
    for text in ("停","停止左手","不要前进2米","前进2米吗","把杯子放在前面","开始抓取"):
        assert parse(text) is None
    w=SimpleNamespace(pages=SimpleNamespace(currentIndex=lambda:1))
    assert not AgentWalk(w).submit("前进2米")


def test_revise_and_interrupt():
    t=WalkTrial(Gait())
    t.request(dict(op="advance",id=1,meters=2))
    for _ in range(65):
        t.tick(fresh=True,clear=True)
    initial=t.origin.copy()
    change=dict(op="amend",id=1,revision=1,meters=1)
    t.request(change)
    assert t.command!=ZERO and t.revision==2 and (t.origin==initial).all()
    with pytest.raises(ValueError):
        t.request(change)
    t.request(dict(op="cancel",id=1))
    assert t.command==ZERO
    with pytest.raises(ValueError):
        t.request(dict(change,revision=2))
    for _ in range(205):
        t.tick(fresh=True,clear=True)
    assert t.reason=="cancelled" and t.state=="stopped"


def test_no_reverse_when_shortened():
    t=WalkTrial(Gait())
    t.request(dict(op="advance",id=1,meters=2))
    for _ in range(100):
        t.tick(fresh=True,clear=True)
    t.request(dict(op="amend",id=1,revision=1,meters=.3))
    assert t.reason=="passed" and t.command==ZERO
