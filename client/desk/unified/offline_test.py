"""Offline tests: no SDK2 transport, hardware or SSH."""
import sys,math,json,time,os
from pathlib import Path
sys.path.insert(1,str(Path(__file__).resolve().parents[1]))
from board import sdk_step as x
class Loop:
    def init(self):
        self.t=0;self.q=[0.]*29;self.path=[];self.phase='';self.events=[]
    def finish(self):pass
    def sleep(self,v):self.t+=v
    def monotonic(self):return self.t
    def xr_step(self,*args):return True
    def write(self,q,v,g,w):
        assert not any(q[:10])
        self.q[12:]=q
        self.path.append((self.phase,q,w))
        return True
    def sample(self):
        return (int(self.t*1000)+100,0,501,0,0,0,0,0,0,True,self.q,[0.]*29,())
    def report(self,p):self.phase=p;self.events.append((p,self.t))
def test():
    cases=0
    for delta in [[0.]*i+[1.]+[0.]*(6-i) for i in range(7)]+[[2,-1,1,2,2,-2,5]]:
        for mode in ['auto','manual','timeout','early']:
            d=Loop()
            def control():
                return ((mode=='manual' and d.phase=='holding' and d.t-d.events[-1][1]>.5)
                    or (mode=='early' and d.phase=='outward' and d.t>2.))
            r=x.execute(dict(tick=100,delta=delta,manual=mode!='auto'),d,None,d,control,d.report)
            assert r['zero_sent'] and d.path[-1][2]==0 and not any(d.q)
            assert r['settled'] and r['returned']
            assert (r['verified']==(mode!='early')) and (bool(r.get('hold_timeout'))==(mode=='timeout'))
            for a,b in zip(d.path,d.path[1:]):
                assert abs(b[2]-a[2])<.012
                assert max(abs(math.degrees(v-u))*100 for v,u in zip(b[1],a[1]))<=(.50001 if b[0]=='returning' else 1.00001)
            cases+=1
    for bad in [[0]*7,[2.1]+[0]*6,[1]*6,[0]*6+[float('nan')]]:
        assert not x.valid(bad)
    print('trajectory cases',cases,'rejections',4)
def gui():
    from PyQt5.QtCore import Qt
    from unittest.mock import patch
    from desk import Desk,app
    from PyQt5.QtTest import QTest
    from connection import LightReader,Profile
    qt=app()
    def fake(reader,stage,*,arm_preview=None,arm_commit=None,**kw):
        if stage==0:return b'RUA_SSH_OK'
        if stage==1:return b'STATE_ONLY\nRUA7_V1'
        if arm_commit:
            req=json.loads(arm_commit.consume(reader));d=Loop()
            def notify(p):
                arm_commit.phase=p;arm_commit.phase_at=time.monotonic()
                if p=='holding':arm_commit.home.wait(3)
            return json.dumps(x.execute(req,d,None,d,arm_commit.home.is_set,notify))
        return (f'STATE {100} 0 0 0 0 0 0'+' 0 0 0'*29+'\nLOCO 0 501 0 0 7301 0\n').encode()
    def wait(fn):
        for i in range(350):
            if fn():return
            QTest.qWait(20)
        raise RuntimeError('UI timeout')
    orig=Desk.open
    with patch.object(LightReader,'_run',fake),patch('connection.load',return_value=None),patch('subprocess.Popen',side_effect=AssertionError('offline only')),patch.object(Desk,'open',lambda self,sim,*a,**kw:orig(self,None if sim else sim,*a,**kw)):
        w=Desk();w.setAttribute(Qt.WA_DontShowOnScreen);w.step_panel=True;w.state_only=True;w.resize(1400,930);w.show();w.open(False,Profile(host='fixture.invalid'));w.joints.setChecked(True)
        wait(lambda:not w.busy)
        pane=w.jointPane;w.next_joint_poll=time.monotonic()+60
        assert not pane.step.isEnabled()
        for i in (0,3,6):pane.offsets[i][0].setValue(1.)
        pane.choice.setCurrentIndex(1);QTest.qWait(200)
        assert pane.step.isEnabled(),pane.status.text()
        if len(sys.argv)>1:pane.grab().save(sys.argv[1])
        pane.step.click();wait(lambda:pane.back.isVisible() and pane.back.isEnabled() and pane.trial.phase=='holding')
        pane.back.click();wait(lambda:not w.busy)
        print(pane.receipt.text());assert not w.session.device.reader.step_used
        pane.choice.setCurrentIndex(0);pane.refresh();pane.step.click();wait(lambda:not w.busy)
        assert not w.session.device.reader.step_used
        print('GUI OK');w.close()
if __name__=='__main__':test();gui()

