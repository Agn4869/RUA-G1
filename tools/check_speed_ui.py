import sys
sys.path.insert(0,'client')
import lab_panel as ui
from PyQt5.QtCore import Qt
from unittest.mock import patch
app=ui.QApplication([])
p=ui.LabPanel()
p.setAttribute(Qt.WA_DontShowOnScreen)
p.resize(1580,920)
p.show()
p.timer.stop()
p.paint_data=lambda:None
assert not p.status_unlock.isEnabled() and not p.unlockbtn.isEnabled()
p.active=True
p.port=10000
p.token='mock'
p.step_token='mock'
p.cancel.set()
s=dict(body=dict(tick=77,mode_pr=0),latched=True,busy=False,arm_enabled=True,hand_enabled=False,
       speed_peak=dict(axis=23,peak=1.77,limit=1.5,phase="takeover",tick=77,axes=[23]),
       arm_plan_speed=.4,body_speed_limit=1.5,last_error="BODY_SPEED")
p.consume(p.generation,"state",s,"")
app.processEvents()
print(p.speed_info.text(),p.permission.text(),p.unlockbtn.isEnabled())
assert '右肩横滚' in p.speed_info.text() and p.unlockbtn.isEnabled()
assert p.status_unlock.isVisible() and p.status_unlock.isEnabled()
with patch.object(ui.QMessageBox,'question',side_effect=AssertionError),patch.object(ui,'post',return_value={'reset':True}) as post:
    p.async_call=lambda kind,fn:p.consume(p.generation,kind,fn(),"")
    p.status_unlock.click()
    post.assert_called_once_with(10000,'mock','reset',{},'mock')
    assert not p.cancel.is_set() and not p.execute.isEnabled()
p.active=False
p.close()
