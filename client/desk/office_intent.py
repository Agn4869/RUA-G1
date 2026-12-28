"""Office simulation tool surface. No text-to-action mapping."""
from office_session import Viewer
import math

def office_tools(session):
    tools = {
        'measure':'只读点测距。target 取 head_check.visible 中的 basket、box 或 fridge_door。frame 必须是当前 head_check.seq 转成字符串。按头部相机坐标回传实测点，非地图距离。',
        'get_state': '重取仿真头部视野和左右臂各七轴关节读数，单位为弧度。无参数。',
        'set_view': '只切换观察视角。view=overview 全景、room 室内、head 机器人、table 果篮桌、fridge 冰箱。不会移动机器人。'
    }
    if not isinstance(session.project, Viewer):
        tools.update(
            raise_right_arm='需要空手待命。仅在果篮桌旁核验右臂待命。持篮时禁止自动放篮。使用隔离 SDK2 通信让同一办公室 G1 抬一次右臂再回位，运动学仿真。无参数。不能抬左臂。',
            navigate='仅在明确要求导航时使用预设路径。不得为了寻找目标而移动。必填 target=table（放果篮的木桌，通常说的桌子）或 fridge（冰箱）。不支持茶几。可携篮移动。路径结束后复查目标视野，不能宣称精确定位。',
            lift='用仿真夹具提起果篮或花篮，不能独立手指抓取。要求在桌旁，头部相机看到果篮。不能擅自放篮。无参数。',
            open='在冰箱前由物理探头推门。要求已经在冰箱前且头部相机看到冰箱门。可以持篮。无参数。'
        )
        if getattr(session,'skill_state',{}).get('station_supported'):
            tools['navigate']+='另可单独明确要求空手去搬箱台，target=box。到台后另查头部视野。搬箱命令不得用此导航替代。'
        if getattr(session,'skill_state',{}).get('box_supported'):
            tools['carry_box']='仅搬运头部视野确认的搬箱台带条码纸箱，空手时以双掌引导，接近后再次视觉确认，不能搬其他箱子。无参数。'
        if getattr(session,'skill_state',{}).get('wave_supported'):
            tools['wave']='空手桌旁以 SDK2 隔离回环挥右手致意两次并回位，核对关节反馈。无参数。'
        if getattr(session,'skill_state',{}).get('place_supported'):
            tools['place']='仅持篮回到原木桌前、看清桌面和果篮时，按明确要求用仿真夹具放回。无参数。'
        if getattr(session,'skill_state',{}).get('close_supported'):
            tools['close_door']='仅在冰箱旁看清开门和可操作部位后，用仿真探头关门。无参数。'
    return tools

def office_observe(session):
    def read():
        # Virtual encoders, not world transforms. Never request the evaluation stream.
        from native.office_sdk import _NAMES
        angles=[round(float(session.d.joint(k).qpos[0]),5) for k in _NAMES[15:29]]
        if not all(math.isfinite(v) for v in angles):raise ValueError('Invalid joint samples')
        obs=dict(source='office',arm_rad=angles)
        from office_policy import inspect_head
        obs['head_check']=inspect_head(session)
        obs['base_epoch']=getattr(session,'base_epoch',0)
        session.decision_frame=obs['head_check']['seq']
        return obs
    return session.worker.submit(read).result()

def office_execute(session,tool,args,emit):
    if tool not in office_tools(session):return dict(ok=False,message='此场景未提供该工具。')
    return session.execute(tool,args,emit)
