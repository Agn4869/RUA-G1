"""Gala Office viewer. A single owning thread drives rendering and the project adapter."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import copy,threading,time,sys,site,math
import numpy as np
if site.getusersitepackages() not in sys.path:sys.path.append(site.getusersitepackages())
import mujoco as mj
from backend import Update
from vision import Frame,center
from office_lidar import scan


import os
ROOT=Path(__file__).resolve().parents[2]/'sim/office'
CAMERAS={'overview':'plan','head':'scale','room':'both','fridge':'fridge_view','table':'scale'}
TITLE={'overview':'全景布局','head':'机器人视角','room':'室内全景','fridge':'冰箱','table':'果篮桌'}
ACTION={'place':'放回果篮','close_door':'关门','carry_box':'搬箱','lift':'提篮','navigate':'前往冰箱','open':'开门'}

class Viewer:
    def __init__(self):
        self.model=mj.MjModel.from_xml_path(str(ROOT.parents[1]/'assets/office/scene'/'g1_table.xml'))
        self.data=mj.MjData(self.model)
        mj.mj_resetDataKeyframe(self.model,self.data,0)
        mj.mj_forward(self.model,self.data)
    def status(self):
        return dict(held=False,busy=False,at_fridge=False,door_angle=0,success=False,phase='仅浏览')
    def close(self):pass

def load_project():
    # The MJCF remains available for inspection while the separate task adapter is absent.
    if not (ROOT/'rua_office.py').is_file():return Viewer()
    if str(ROOT) not in sys.path:sys.path.append(str(ROOT))
    from rua_office import Office
    return Office()

class OfficeSession:
    simulated=True
    def __init__(self,loader=load_project):
        self.closed=threading.Event()
        self.worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='Office')
        self.loader=loader
        self.memory=[]
        self.manual_view=self.turn_view=0
        self.refresh_job=None
        self.seq=0
        self.view='overview'
        self.project=None
        self.skill_state={}
        self.arm_snapshot=()
        self.permit=None
        self.active_tool=''
        self.base_epoch=0
        self.decision_frame=0
        self.head_samples=None
        self.decision_binding=None
        self.renderer=None
        self.error=''
        self.audit=None
        self.cancel=threading.Event()
        self.contact_seen=False
        self.probe_seen=False
        self.action_event=lambda *a,**k:None

    def close(self):
        if self.closed.is_set():return
        self.closed.set()
        def cleanup():
            if getattr(self,'_office_wire',None):
                from native.office_sdk import close_office
                close_office(self)
            if self.renderer:self.renderer.close()
            if self.project and hasattr(self.project,'close'):self.project.close()
        self.worker.submit(cleanup)
        self.worker.shutdown(wait=False)

    def run(self,text,emit):
        if self.closed.is_set():return
        if text not in ('@open','@refresh'):raise ValueError('System events only')
        return self.worker.submit(self.turn,text,emit,{}).result()

    def change_camera(self,view,emit):
        if view not in CAMERAS or self.closed.is_set():return
        self.manual_view+=1
        self.view=view
        # Motion draws directly from snapshots. During model latency the renderer
        # thread is free, so UI view changes need not wait for a network response.
        if self.refresh_job is None or self.refresh_job.done():
            self.refresh_job=self.worker.submit(self.turn,'@refresh',emit,{})

    def execute(self,tool,args,emit):
        if self.closed.is_set() or self.cancel.is_set():return dict(ok=False,message='已取消。')
        def execute_once():
            self.active_tool=tool
            self.skill_state=dict(self.skill_state,active_tool=tool)
            try:return self.turn(tool,emit,args)
            finally:
                self.active_tool=''
                self.skill_state=dict(self.skill_state,active_tool='')
        return self.worker.submit(execute_once).result()

    def load(self):
        self.project=p=self.loader()
        self.m,self.d=p.model,p.data
        self.base_z=float(self.d.body('basket').xpos[2])
        self.m.vis.quality.shadowsize=1536
        self.m.vis.quality.offsamples=2
        self.renderer=mj.Renderer(self.m,480,640,max_geom=max(5000,self.m.ngeom+100))
        self.views=mj.MjvOption()
        self.views.geomgroup[3]=0
        self.views.geomgroup[2]=1
        self.mode='仅浏览' if isinstance(p,Viewer) else '引导演示'
        self.save_skills(dict(p.status()))

    def save_skills(self,st):
        # Only the scene owner or integration thread reads mutable model data.
        # The GUI sees an immutable-by-convention snapshot, never a live mjData.
        from native.joint_trial import snapshot
        self.arm_snapshot=snapshot(self)
        if isinstance(self.project,Viewer):
            self.skill_state={'viewer':True}
            return
        from native.office_sdk import _NAMES,_READY
        if not hasattr(self,'_skill_q'):
            self._skill_q=[int(self.m.joint(name).qposadr[0]) for name in _NAMES[22:29]]
        visible={k:bool(st.get(k)) for k in ('held','at_table','at_fridge','busy','handle_contact')}
        visible.update(door_open=bool(st['door_angle']>15),
                       basket_in_range=bool(st['basket_distance_m']<=.75),
                       basket_resting=bool(abs(st['basket_lift_m'])<=.02),
                       stopped=bool(getattr(self.project,'_stopped',False)),
                       tool_closed=bool(getattr(self.project,'_tool_closed',False)),
                       right_ready=bool(np.allclose(self.d.qpos[self._skill_q],_READY,rtol=0,atol=.002)))
        visible['station_supported']='at_box_station' in st
        visible['at_box_station']=bool(st.get('at_box_station'))
        visible['box_supported']=bool(visible['station_supported'] and callable(getattr(self.project,'confirm_box_view',None)) and
            {'box_phase','at_box','box_gripped','box_stable','box_travel_m','box_carried_m','box_palm_up_N','box_on_table'}<=st.keys())
        visible['box_done']=bool(getattr(getattr(self.project,'_box',None),'done',False))
        from native import office_sdk
        visible['wave_supported']=callable(getattr(office_sdk,'office_wave',None))
        visible['place_supported']={'basket_stable','basket_on_table','basket_rest_s'}<=st.keys()
        visible['close_supported']={'door_closed','door_stable_s','door_push_contact'}<=st.keys()
        visible['can_close']=getattr(self,'can_close',False)
        visible['active_tool']=self.active_tool
        self.skill_state=visible

    def state(self):
        st=dict(self.project.status())
        d=self.d
        st['door_angle']=float(np.degrees(d.joint('fridge_door_hinge').qpos[0]))
        st['height']=float(d.body('basket').xpos[2])-self.base_z
        st['xy']=d.body('pelvis').xpos[:2].copy()
        st['range']=float(np.linalg.norm(st['xy']-d.body('fridge_cabinet').xpos[:2]))
        support=False
        for i,c in enumerate(d.contact):
            names={self.m.body(int(self.m.geom_bodyid[int(j)])).name for j in c.geom}
            if not ('basket' in names or 'probe' in names):continue
            force=np.zeros(6)
            mj.mj_contactForce(self.m,d,i,force)
            if force[0]<=.001:continue
            if 'basket' in names and any(x.startswith('guide_') for x in names):
                self.contact_seen=True
                support=True
            if names=={'probe','fridge_door'}:self.probe_seen=True
        st['guide_contact']=support
        st['held']=bool(st.get('held') and st['height']>.02)
        st['at_fridge']=bool(st.get('at_fridge') and st['range']<1.65)
        self.save_skills(st)
        if self.audit:self.audit(st)
        return st

    def capture(self,data=None,*,sensor_view=None):
        moving=data is not None
        if data is None:data=self.d
        view=sensor_view or self.view
        self.seq+=1
        r=self.renderer
        self.views.geomgroup[4]=int(view!='overview')
        r.disable_depth_rendering()
        r.update_scene(data,camera=CAMERAS[view],scene_option=self.views)
        if view=='head':
            # Reconstruct the rev_1_0 D435 optical frame from the current robot torso.
            torso=data.body('torso_link')
            rot=torso.xmat.reshape(3,3)
            theta=.830776724
            for c in r.scene.camera:
                c.pos[:]=torso.xpos+rot@np.array([.0576235,.01753,.42987])
                c.forward[:]=rot@np.array([math.cos(theta),0,-math.sin(theta)])
                c.up[:]=rot@np.array([math.sin(theta),0,math.cos(theta)])
                c.frustum_center=0.
                c.frustum_top=c.frustum_near*240/604.0128784
                c.frustum_bottom=-c.frustum_top
                c.frustum_width=0.
        if moving:r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
        rgb=r.render().copy()
        if view=='head':
            r.enable_depth_rendering()
            z=r.render().copy()
            z[~np.isfinite(z)|(z>=self.m.stat.extent*self.m.vis.map.zfar*.99)]=0
        else:z=np.zeros((480,640),np.float32)
        try:cloud=None if sensor_view else scan(self.m,data)
        except Exception:cloud=None  # Surface missing scans without hiding a stop receipt.
        f=Frame(rgb,z,(604.0128784,604.0128784,319.5,239.5),self.seq,time.monotonic(),True,cloud)
        f.view=view
        if view=='overview':
            eye=data.cam_xpos[self.m.camera('plan').id]
            R=data.cam_xmat[self.m.camera('plan').id].reshape(3,3)
            x,y,z=(data.body('pelvis').xpos-eye)@R
            focal=240/math.tan(math.radians(self.m.camera('plan').fovy[0])/2)
            if z<0:f.robot_uv=(320-focal*x/z,240+focal*y/z)
        return f

    def turn(self,task,emit,args):
        notes=[]
        send=self.action_event
        def show(msg='',phase='',frame=None,target=None):
            if self.closed.is_set():return
            f=frame if frame else self.capture()
            emit(Update(f,target,self.mode+' · '+TITLE[f.view],phase,msg,evidence=tuple(notes)))
        def done(msg,ok=False,changed=False,phase=''):
            show()
            return dict(ok=bool(ok),message=msg,changed=bool(changed),evidence=notes,phase=phase or ('feedback' if ok else 'failed' if changed else 'denied'))
        try:
            if task=='@open':
                self.load()
                notes.extend(('这是办公室仿真。本地引导与 SDK2 抬右臂共用一个模型。','全景供观察，右侧为机器人处的模拟激光回波。'))
                return show('已打开办公室，可切换机器人视角。' if self.mode=='仅浏览' else '模型只用头部相机和关节回读，全景仅供观察。')
            if task=='@refresh':return show()
            if self.closed.is_set() or self.cancel.is_set():return dict(ok=False,message='已取消。')
            if task=='measure':
                from office_guide import measurement
                return measurement(self,args)
            if task in ACTION or task in ('wave','raise_right_arm'):
                expected,self.decision_binding=self.decision_binding,None
                if expected is not None and (expected!=(self.decision_frame,self.base_epoch)):
                    return dict(ok=False,phase='denied',changed=False,message='决策所依据的观测已变化，未执行。',code='STALE_FRAME')
                self.decision_frame=0
                if self.permit is None:return done('本轮没有动作授权。')
                why=self.permit.consume(task,args,self)
                if why:return dict(ok=False,phase='denied',message=why)
            if task in ('wave','raise_right_arm'):
                if args or isinstance(self.project,Viewer):return done('抬臂工具参数或场景不适用。')
                from native import office_sdk
                office_arm=office_sdk.office_wave if task=='wave' else office_sdk.office_arm
                latest=[]
                def report(phase,message,**fields):
                    latest.append(phase)
                    detail='  '.join(k+'='+str(v) for k,v in fields.items())
                    if phase in ('feedback','unknown','denied','stopped','failed'):
                        notes.append(message+' '+detail)
                    else:send(phase,message,detail)
                data=office_arm(self,emit,report)
                self.save_skills(dict(self.project.status()))
                data['evidence']=list(data.get('evidence',[]))+notes
                data['phase']=latest[-1] if latest else 'unknown'
                return data
            send('received','办公室已收到请求，核对前置条件。')
            if task=='set_view' and set(args)=={'view'} and args['view'] in CAMERAS:
                if self.manual_view!=self.turn_view:return done('本轮手动选过镜头，保留手动视角。')
                self.view=args['view']
                return done('已切换到'+TITLE[self.view]+'。',True,True)
            if task=='get_state' and not args:return done('已读取当前仿真状态。',True)
            if task not in ACTION or isinstance(self.project,Viewer):return done('此场景不支持该操作。')
            st=self.state()
            if st['busy']:return done('上一步尚未结束。')
            box=None
            if task=='carry_box':
                if 'at_box_station' in st and not st['at_box_station']:return done('当前不在搬箱台，未执行。')
                if not self.skill_state.get('box_supported'):return done('搬箱台或视觉复核接口尚未接入。')
                if st.get('held') or st.get('handle_contact') or self.skill_state.get('tool_closed'):
                    return done('持篮占手，搬箱需要双手空闲。')
                from box_evidence import BoxEvidence
                box=BoxEvidence()
            label=ACTION[task]
            target=args.get('target')
            if task=='navigate':
                from office_policy import DESTINATIONS
                if set(args)!={'target'} or target not in DESTINATIONS:return done('没有对应的导航目标。')
                if target=='box':
                    if 'at_box_station' not in st:return done('当前办公室尚未接入搬箱台路线。')
                    if st['held'] or st.get('handle_contact') or self.skill_state.get('tool_closed'):
                        return done('前往搬箱台需要双手空闲。')
                goal='at_box_station' if target=='box' else 'at_'+target
                place={'table':'果篮桌旁','fridge':'冰箱前','box':'搬箱台'}[target]
                label='前往'+place
                if st.get(goal):return done('已经在'+place+'，没有移动。',True)
            elif args:return done('工具参数不适用。')
            if task=='place' and not self.skill_state.get('place_supported'):return done('场景尚未接入放篮。')
            if task=='close_door' and not self.skill_state.get('close_supported'):return done('场景尚未接入关门。')
            if task=='lift' and st['held']:return done('夹具已经提着果篮，没有重复提起。',True)
            if task=='lift' and not st.get('at_table'):return done('需要先到果篮桌旁。')
            if task=='open' and not st['at_fridge']:return done('还没有到冰箱旁，未开门。')
            if task=='open' and st['door_angle']>15:return done('冰箱门已经打开，未重复操作。',True)
            watch=None
            if task in ('navigate','carry_box'):
                from navigation_guard import Watch
                watch=Watch(self)
                check=watch.read()
                def halt(reading,moving):
                    msg=reading.reason+('，已中止行走。' if moving else '，未起步。')
                    notes.append(watch.evidence)
                    return dict(done(msg,False,moving,'stopped' if moving else 'denied'),code='LIDAR_STOP')
                if check.blocked:return halt(check,False)
                notes.append(watch.evidence)
            self.probe_seen=False
            self.contact_seen=False
            notes.append({'place':'仿真夹具放回桌面并撤离。','close_door':'仿真探头关门。','carry_box':'本地双掌引导，伸手前须复核头部视野。','lift':'引导夹具接触提梁，未验证灵巧手独立握持。','navigate':'连续步态轨迹与腿部逆解，未验证全身平衡。','open':'物理探头推动冰箱门，未验证手指拉开。'}[task])
            if self.cancel.is_set() or self.closed.is_set():return done('已取消，未开始动作。')
            options=dict(args)
            if task=='open':
                from inspect import signature
                if 'follow_door' in signature(self.project.start).parameters:
                    options['follow_door']=True
                    notes.append('仿真引导转腰跟看门板，头部相机重新取景。')
            started=self.project.start(task,recheck=True) if box else self.project.start('place_basket' if task=='place' else task,**options)
            new=self.state()
            if started is not False and task in ('navigate','carry_box'):
                self.base_epoch+=1
                self.head_samples=None
            if started is False:return done(new.get('message') if (box or task in ('place','close_door')) and new.get('message') else '任务未启动，请检查当前姿态与目标。')
            initial_goal=float(new.get('distance_to_goal_m',0))
            def live(feedback):
                if box:
                    return f'距箱心 {feedback["box_distance_m"]:.2f} 米 · 抬升 {max(0.,feedback["box_lift_m"])*100:.1f} 厘米 · 搬移 {feedback["box_travel_m"]*100:.1f} 厘米'
                if task=='navigate':
                    return f'距停靠点 {initial_goal:.2f} → {float(feedback.get("distance_to_goal_m",0)):.2f} 米'
                if task=='place':return f'桌面支撑 {feedback["basket_table_normal_N"]:.2f} 牛 · 静置 {feedback["basket_rest_s"]:.1f} 秒'
                if task=='close_door':return f'门角 {feedback["door_angle"]:.1f}° · 关门后静置 {feedback["door_stable_s"]:.1f} 秒'
                if task=='lift':
                    return f'升高 {max(0.,feedback["height"]*100):.1f} 厘米 · '+('夹具承托中' if feedback['guide_contact'] else '等待夹具接触')
                return f'门角 {st["door_angle"]:.1f}° → {feedback["door_angle"]:.1f}° · '+('已接触' if self.probe_seen else '等待探头接触')
            send('running','场景评估 · '+live(new),'办公室已接受动作，开始仿真。')
            # The renderer consumes only the most recent snapshot. Physics advances
            # every 20 ms inside the adapter, regardless of the display rate.
            from collections import deque
            snapshots=deque(maxlen=1)
            pending=threading.Event()
            checked=threading.Event()
            proof={}
            def integrate():
                deadline=time.monotonic()+210
                last=last_note=0.
                st=new
                while st.get('busy'):
                    if self.closed.is_set() or self.cancel.is_set() or time.monotonic()>deadline:
                        if hasattr(self.project,'stop'):self.project.stop()
                        return None
                    if watch:
                        check=watch.read()
                        if check.blocked:
                            proof['lidar_stop']=check
                            self.project.stop()
                            return None
                        if self.closed.is_set() or self.cancel.is_set() or time.monotonic()>deadline:
                            self.project.stop()
                            return None
                    self.project.step(.05)
                    st=self.state()
                    if box:
                        confirmed=box.update(st)
                        if confirmed:
                            notes.append(confirmed)
                            send('received',confirmed,'仿真接触与运动回读')
                        if st['box_phase']=='await_view':
                            pending.set()
                            while not checked.wait(.03):
                                if self.closed.is_set() or self.cancel.is_set() or time.monotonic()>deadline:
                                    self.project.stop()
                                    return None
                            visible=proof.get('visible',False) and not (self.cancel.is_set() or self.closed.is_set())
                            proof['accepted']=bool(self.project.confirm_box_view(visible)) and visible
                            st=self.state()
                            if not proof['accepted']:
                                if st.get('busy'):self.project.stop()
                                return st
                    now=time.monotonic()
                    if now-last_note>.48:
                        send('running','场景评估 · '+live(st),str(st.get('phase','')))
                        last_note=now
                    if now-last>.10:
                        snapshots.append((copy.copy(self.d),str(st.get('phase',''))[:15]))
                        last=now
                    self.closed.wait(.023)
                if watch:
                    check=watch.read()
                    if check.blocked:
                        proof['lidar_stop']=check
                        self.project.stop()
                        return None
                    notes.append(watch.evidence)
                return st
            with ThreadPoolExecutor(max_workers=1,thread_name_prefix='OfficeMotion') as steps_worker:
                job=steps_worker.submit(integrate)
                try:
                    snapshot=None
                    rendered=None
                    while not job.done() and not self.closed.is_set():
                        if pending.is_set() and not checked.is_set():
                            # Integration is paused at await_view. The GL owner reads the
                            # exact stopped pose before giving the simulator its answer.
                            from office_policy import inspect_head
                            view=inspect_head(self)
                            proof['visible']='box' in view['visible']
                            info=f'伸手前复核 · 头部帧 {view["seq"]} · '+view['note']
                            notes.append(info)
                            send('received' if proof['visible'] else 'denied',info,'接近后独立采集，未使用全景。')
                            checked.set()
                        if snapshots:
                            snapshot,phase=snapshots.pop()
                        elif snapshot is None or rendered==self.view:
                            self.closed.wait(.008)
                            continue
                        # A click can re-render the last complete physics snapshot
                        # immediately, without enqueueing a new action or stepping it.
                        frame=self.capture(snapshot)
                        rendered=frame.view
                        if rendered==self.view:
                            show(phase=label+' · '+phase,frame=frame)
                except Exception:
                    self.cancel.set()
                    raise
                result=job.result()
            if self.closed.is_set():return
            if result is None:self.save_skills(dict(self.project.status()))
            if 'lidar_stop' in proof:return halt(proof['lidar_stop'],True)
            if result is None:return done('已中止，结果未确认，请重置仿真。' if self.cancel.is_set() else '仿真超时，结果未知。',phase='stopped' if self.cancel.is_set() else 'unknown')
            new=result
            steps=float(np.linalg.norm(new['xy']-st['xy']))
            if not box:notes.append(f'场景反馈 · 果篮高度变化 {new["height"]*100:.1f} 厘米 · 门铰链 {new["door_angle"]:.1f}°')
            if not box:notes.append(f'机器人平面位移 {steps:.2f} 米 · 到冰箱参考点 {new["range"]:.2f} 米')
            notes.append(live(new))
            success=bool(new.get('success'))
            if box:
                notes.append(box.summary)
                ok=bool(success and proof.get('accepted') and box.complete)
                msg='纸箱已搬移并放稳。' if ok else ('当前视野没看到可搬纸箱，已停止，未伸手。' if proof.get('visible') is False else '搬运未获完整确认。'+box.summary)
                elapsed=float(new.get('sim_time_s',0))-float(st.get('sim_time_s',0))
                changed=elapsed>0. or abs(new['box_travel_m']-st['box_travel_m'])>.001
                feedback=done(msg,ok,changed)
                feedback.update(path_finished=bool(proof.get('accepted')),physical_verified=ok,peak_lift_cm=box.peak_lift_cm,
                                travel_cm=round(new['box_travel_m']*100,1),settled=bool(box.complete and new['box_stable']))
                if not ok and proof.get('visible') is not False:
                    feedback['message']='搬运未通过验收。'+str(new.get('message') or box.summary)
                return feedback
            if task=='place':
                ok=bool(success and new['basket_on_table'] and new['basket_stable'] and not new['held'] and not new['handle_contact'])
                msg='评估确认果篮撤手落稳。' if ok else '评估未确认果篮放稳。'
            elif task=='close_door':
                ok=bool(success and new['door_closed'] and new['door_push_contact'] and new['door_stable_s']>=.5)
                msg='评估确认探头关门。' if ok else '评估未确认关门。'
            elif task=='lift':
                ok=success and new['held'] and self.contact_seen
                msg='夹具已提起果篮，未验证手指独立握持。' if ok else '未确认果篮被稳定提起。'
            elif task=='navigate':
                ok=success and new.get(goal,False) and steps>.05 and (not st['held'] or new['held'])
                msg='已沿引导路线到达'+place+'。' if ok else '未确认到达'+place+'或持篮状态变化。'
            else:
                ok=success and self.probe_seen and new['door_angle']>15 and new['door_angle']>st['door_angle']+5
                msg=f'探头已推开冰箱门，铰链转到 {new["door_angle"]:.1f}°。' if ok else '没有确认探头成功打开冰箱门。'
            if task!='place' and st['held'] and not new['held']:msg+=' 当前未确认持篮。'
            return dict(done(msg,ok,True),path_finished=True)
        except Exception as e:
            self.error=type(e).__name__+': '+str(e)[:200]
            if not self.closed.is_set():
                emit(Update(None,None,'办公室暂停',answer='办公室模型或反馈不可用，请从场景菜单重置。' if task.startswith('@') else '',failed=True))
            return dict(ok=False,message='办公室反馈不可用，请重置场景。',phase='unknown')
