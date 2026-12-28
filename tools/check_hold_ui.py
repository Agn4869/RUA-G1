"""Offline Qt integration with a loopback server and recording sink only."""
import sys,glob,time,threading
sys.path[:0]=['client','tests',glob.glob("wheel/*.whl")[0]]
from PyQt5.QtCore import Qt
from unittest.mock import patch
import lab_panel as ui
from test_lab import body,Limits,Recording,NS
from g1_lab import Lab,Data,make_server
data=Data()
out=Recording(NS(now=time.monotonic))
def read():
 b=body(time.monotonic())
 b['tick']=int(time.monotonic()*1000)
 if out.frames:b['q'][12:]=out.frames[-1][1]
 return b,{}
data.read=read
lab=Lab(data,Limits(),arm=out)
server=make_server(lab,NS(ticks=NS(counts={})), "mock", "mock-write", 0)
threading.Thread(target=server.serve_forever,daemon=True).start()
app=ui.QApplication([])
p=ui.LabPanel()
p.setAttribute(Qt.WA_DontShowOnScreen)
p.resize(1650,920)
p.show()
# Mode can be drafted offline. Exercise the actual popup, not just the setter.
from PyQt5.QtTest import QTest
app.processEvents()
assert p.arm_mode.isEnabled()
QTest.mouseClick(p.arm_mode, Qt.LeftButton)
app.processEvents()
assert p.arm_mode.view().isVisible()
QTest.keyClick(p.arm_mode.view(), Qt.Key_Down)
QTest.keyClick(p.arm_mode.view(), Qt.Key_Return)
assert p.arm_mode.currentIndex()==1 and not p.preview.isEnabled()
p.online=True
p.st=dict(body=body(time.monotonic()),arm_enabled=True)
p.buttons()
assert p.arm_mode.isEnabled() and not p.preview.isEnabled() and not p.execute.isEnabled()
with patch.object(p,"async_call") as request:
    p.preview_action()
    request.assert_not_called()
p.disconnect_lab()
assert p.arm_mode.currentIndex()==1 and not p.execute.isEnabled()
p.arm_mode.setCurrentIndex(0)
p.cancel=threading.Event()
p.host.clear()
p.port=server.server_port
p.token='mock'
p.step_token='mock-write'
p.active=True
p.began=time.monotonic()
p.twin.render_pose=lambda *a,**k:None
p.feedback.start=lambda *a:None
def wait(test,timeout=12):
 end=time.monotonic()+timeout
 while time.monotonic()<end:
    app.processEvents()
    if test():return
    time.sleep(.01)
 raise AssertionError((p.result.text(),p.info.text(),p.permission.text(),p.pending,lab.error))
try:
 wait(lambda:p.online)
 assert p.arm_mode.currentIndex()==0 and p.arm_mode.isEnabled()
 p.arm_mode.setCurrentIndex(1)
 p.device.setCurrentIndex(1)
 with patch.object(ui.QMessageBox,'question',return_value=ui.QMessageBox.Yes):
    for k in (1,2):
        p.arm_spins[1].setValue(4)
        assert p.preview.isEnabled()
        p.preview.click()
        wait(p.execute.isEnabled)
        p.execute.click()
        wait(lambda:p.at_hold and p.preview.isEnabled())
        assert not p.arm_mode.isEnabled()
        assert abs(out.frames[-1][1][11]-.0698*k)<.00001
        print(k,p.result.text(),out.frames[-1][1][11],p.release_btn.isEnabled())
    assert p.st["smooth_return"]
    p.release_btn.click()
    wait(lambda:p.st.get("return_status"))
    print(p.permission.text())
    wait(lambda:not p.running)
    print(p.result.text(),lab.error,out.frames[-1][2])
    assert out.frames[-1][2]==0 and not lab.stop.is_set() and out.frames[-1][1][11]==0
    wait(lambda:not p.st['busy'])
    p.arm_mode.setCurrentIndex(0)
    p.arm_spins[1].setValue(-2)
    p.preview.click()
    wait(p.execute.isEnabled)
    p.execute.click()
    wait(lambda:not p.running)
    assert not lab.stop.is_set() and out.frames[-1][2]==0
    print(p.result.text())
finally:
 lab.halt()
 if lab.worker:lab.worker.join(2)
 p.timer.stop()
 server.shutdown()
 server.server_close()
