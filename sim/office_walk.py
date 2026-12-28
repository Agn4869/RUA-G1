import numpy as np,time,math,mujoco as mj
from walk import Gait
COMMANDS={'forward':(.14,0.,0.),'back':(-.25,0.,0.),'left':(0.,0.,.4),'right':(0.,0.,-.4)}
def walk(skills,key,stop,publish,speed=1):
    s=skills.s;m=s.m;d=s.d
    if s.skill_state.get('held') or s.skill_state.get('busy') or s.skill_state.get('handle_contact'):return '当前有接触或任务，请先结束。'
    if not hasattr(skills,'gait'):skills.gait=Gait()
    g=skills.gait
    idx=np.array([m.joint(n).qposadr[0] for n in g.names])
    base=d.qpos.copy()
    root=m.body('pelvis').id
    robot=m.body_rootid[m.geom_bodyid]==m.body_rootid[root]
    yaw=2*math.atan2(base[6],base[3])
    R=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    shadow=mj.MjData(m);shadow.qpos[:]=base
    fixture=np.array([m.body(i).name.startswith(('guide_','probe')) for i in m.geom_bodyid])
    def hits():
        mj.mj_forward(m,shadow)
        return {(a,b) for a,b in shadow.contact.geom if not fixture[a] and not fixture[b] and robot[a]!=robot[b] and min(shadow.geom_xpos[a,2],shadow.geom_xpos[b,2])>.025}
    initial=hits()
    trajectory=[]
    for k,(q,j) in enumerate(g.run(COMMANDS[key])):
        if stop.is_set():return '行走已取消。'
        row=base.copy()
        row[:2]=base[:2]+R@q[:2]
        row[2]=q[2]
        mj.mju_mulQuat(row[3:7],base[3:7],q[3:7])
        row[idx]=j
        blend=min(1.,k/35,(224-k)/45)
        row[idx]=base[idx]+blend*(row[idx]-base[idx])
        # Keep office manipulation pose near the table until the upper body clears it.
        row[skills.indices[15:]]=base[skills.indices[15:]]
        row[2]=base[2]+blend*(row[2]-base[2])
        if blend<1:
            rot=row[3:7].copy();rot[1:3]*=blend
            row[3:7]=rot/np.linalg.norm(rot)
        shadow.qpos[:]=row
        if hits()-initial:print(k,[(m.body(m.geom_bodyid[i]).name,m.geom(i).name,shadow.geom_xpos[i].round(2)) for pair in hits()-initial for i in pair][:8]);return '预计会碰到场景物体，未移动。请换个方向。'
        trajectory.append(row)
    if np.linalg.norm(trajectory[-1][:2]-trajectory[-21][:2])>.03:return '步态未稳定，未执行。'
    t=time.monotonic()
    for k,row in enumerate(trajectory):
        if stop.is_set():break
        d.qpos[:]=row;mj.mj_forward(m,d);skills.snapshot();publish()
        if speed:time.sleep(max(0,t+(k+1)*.02/speed-time.monotonic()))
    if stop.is_set():
        before=d.qpos.copy()
        for f in np.linspace(0,1,18):
            d.qpos[idx]=before[idx]*(1-f)+base[idx]*f
            d.qpos[2]=before[2]*(1-f)+base[2]*f
            d.qpos[4:6]=before[4:6]*(1-f);d.qpos[3:7]/=np.linalg.norm(d.qpos[3:7])
            mj.mj_forward(m,d);skills.snapshot();publish()
            if speed:time.sleep(.02)
    s.base_epoch+=1;s.save_skills(s.state())
    dist=np.linalg.norm(d.qpos[:2]-base[:2]);angle=math.degrees(2*math.atan2(d.qpos[6],d.qpos[3])-yaw)
    return ('已停止' if stop.is_set() else '行走完成')+f' · 位移 {dist:.2f} 米，转向 {(angle+180)%360-180:.1f}°。'

