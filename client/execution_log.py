"""Local, one file per confirmed operator request. Never stores credentials."""
from datetime import datetime
from pathlib import Path
import time, json, math
from joint_controls import NAMES

FINGERS=['拇指弯曲','拇指旋转','食指','中指','无名指','小指']
FOLDER=Path(__file__).resolve().parents[1]/'audit'/'executions'
class Run:
    def __init__(self,kind,title,unit='',axes=None,goals=None,meta=None):
        self.path=FOLDER/datetime.now().strftime('%Y%m%d-%H%M%S-%f.json')
        self.start=time.monotonic()
        self.axes=axes or {}
        self.goals=goals or []
        self.obj=dict(kind=kind,title=title,unit=unit,status='执行中',duration=0,
                      rows={key:[] for key in self.axes})
        if meta:
            self.obj.update(meta)
        self.flush()

    @classmethod
    def hand(cls,cmd):
        row=cmd['axis']
        selected=[row] if row>=0 else range(6)
        side='左手' if cmd['side']=='left' else '右手'
        value=cmd['value']
        if cmd.get('pre_grasp'):
            from hand_motion import PRE_GRASP
            goals=list(PRE_GRASP)
            tool=cmd.get('tool') or 'hand_pre_grasp'
            meta=dict(tool=tool,side=cmd['side'],target=goals)
            return cls('灵巧手',side+' · 预抓握',' / 1000',{FINGERS[j]:j for j in selected},goals,meta)
        if cmd.get('cycle'):
            action='食指往返'
            tool=cmd.get('tool') or 'index_cycle'
        elif row>=0:
            action=f'{FINGERS[row]}  {value/10:g}%'
            tool=cmd.get('tool') or 'hand_set_finger'
        else:
            action={0:'全张',200:'轻合',1000:'握拳'}.get(value,f'开度 {100-value/10:g}%')
            tool=cmd.get('tool') or ('hand_open' if value==0 else 'hand_close')
        goals=list(cmd['base']) if row>=0 and 'base' in cmd else [value]*6
        if row>=0:
            goals[row]=value
        meta=dict(tool=tool,side=cmd['side'],target=goals)
        return cls('灵巧手',side+' · '+action,' / 1000',{FINGERS[j]:j for j in selected},goals,meta)

    @classmethod
    def step(cls,plan,action,adjust):
        arm=plan['kind']=='arm'
        idx=[j for j,(a,b) in enumerate(zip(plan['start'],plan['target'])) if abs(a-b)>1e-7]
        names={NAMES[j+12] if arm else FINGERS[j]:j for j in idx}
        label='微调' if adjust else '持续保持' if action.get('hold') else '单步回位'
        if not arm:label='左手' if action.get('side')=='left' else '右手'
        title=label+' · '+('、'.join(names) if len(names)<=2 else f'{len(names)} 轴联动')
        return cls('手臂' if arm else '灵巧手',title,'°',names,[math.degrees(x) for x in plan['target']])

    def link(self,task):
        trace=(task or {}).get('trace')
        if getattr(trace,'run',None) and hasattr(trace.run,'path'):
            self.obj.update(task_id=trace.run.path.name,round=trace.number)
            self.flush()

    def sample(self,q):
        t=round(time.monotonic()-self.start,3)
        for name,i in self.axes.items():
            if i<len(q) and math.isfinite(q[i]):
                self.obj['rows'][name].append([t,self.goals[i],round(q[i],3)])

    def sample_frame(self,frame):
        if not frame or len(frame)<4:return
        self.sample(frame[0])
        self.obj['actual']=list(frame[0])
        self.obj['speed']=list(frame[1])
        self.obj['current']=list(frame[2])
        self.obj['sdk_state']=list(frame[3])

    def flush(self):
        try:
            FOLDER.mkdir(exist_ok=True,parents=True)
            tmp=self.path.with_suffix('.tmp')
            tmp.write_text(json.dumps(self.obj,ensure_ascii=False),encoding='utf8')
            tmp.replace(self.path)
        except OSError as exc:
            import logging
            logging.warning('执行记录写入失败 %s',exc)
    def finish(self,status,detail='',reason=''):
        self.obj.update(status=status,detail=detail,duration=round(time.monotonic()-self.start,2))
        if reason:
            self.obj['reason']=reason
        self.flush()
