"""Read-only projections of the live Office tool registry and simulation snapshot."""
import json,os,stat,ctypes
from dataclasses import dataclass
from pathlib import Path

READY='已掌握'
ACTIVE='执行中'
WAIT='暂时不可用'
ABSENT='未接入'
@dataclass(frozen=True)
class Item:
    key:str
    title:str
    path:str
    hint:str
    status:str
    example:str=''

LABELS={'carry_box':'搬运纸箱','lift':'提起果篮','open':'打开冰箱门','raise_right_arm':'抬右臂并回位',
        'wave':'挥手致意','place':'放回果篮','close_door':'关闭冰箱门'}
PLACES={'table':'果篮桌','fridge':'冰箱','box':'搬箱台'}
def phrase(step):
    tool,option=step
    if tool=='navigate':return '前往'+PLACES[option]
    return LABELS[tool]

def blocked(step,s,can_walk=True):
    tool,t=step
    if s.get('stopped'):return '上次动作已中止，请先重置办公室'
    if s.get('busy'):return '等待当前动作完成'
    if tool=='carry_box':
        if s.get('held') or s.get('tool_closed') or s.get('handle_contact'):return '持篮占手，搬箱需要双手空闲'
        if s.get('box_done'):return '本轮纸箱已搬运'
    if tool=='lift':
        if s.get('held'):return '已提着果篮，无法重复提起'
        if s.get('tool_closed'):return '夹具已闭合，需重置仿真'
        if not s.get('at_table'):return '请先到果篮桌旁'
        if not s.get('basket_in_range'):return '果篮超出夹具范围'
    if tool=='place':
        if not s.get('held'):return '需要先提着果篮'
        if not s.get('at_table'):return '请先带果篮回到果篮桌旁'
    if tool in ('open','close_door'):
        if tool=='open' and s.get('door_open'):return '冰箱门已打开'
        if tool=='close_door' and not s.get('door_open'):return '当前未确认冰箱门处于打开状态'
        if not s.get('at_fridge'):return '请先到冰箱旁'
        if tool=='close_door' and s.get('can_close') is False:return '当前头部视野未确认打开的活动门'
    if tool=='navigate' and t=='box':
        if not s.get('station_supported'):return '当前未接入搬箱台路线'
        if s.get('held') or s.get('handle_contact'):return '前往搬箱台需要双手空闲'
        if s.get('at_box_station'):return '已在搬箱台'
    if tool=='navigate' and t!='box' and s.get('at_'+t):return '已在'+PLACES[t]+'旁，无需移动'
    if tool in ('raise_right_arm','wave'):
        if s.get('held') or s.get('handle_contact') or s.get('tool_closed'):return '右臂动作要求空手待命'
        if not s.get('at_table'):return '请先回到果篮桌旁'
        if not s.get('right_ready') or not s.get('basket_resting'):return '右臂或果篮未复位，请先重置仿真'
    return ''

def combination_reason(steps,s):
    # Test nominal prerequisites only, never touch Office or dispatch a command.
    hypothetical=dict(s)
    for i,(tool,t) in enumerate(steps,1):
        reason=blocked((tool,t),hypothetical)
        if reason:return f'第 {i} 步 · '+reason
        if tool=='navigate':
            hypothetical.update(at_table=t=='table',at_fridge=t=='fridge')
            if t=='table' and not hypothetical.get('held'):
                hypothetical.update(right_ready=True,basket_in_range=True)
        elif tool=='lift':hypothetical.update(held=True,handle_contact=True,basket_resting=False,tool_closed=True)
        elif tool=='place':hypothetical.update(held=False,handle_contact=False,basket_resting=True,tool_closed=False)
        elif tool=='open':hypothetical.update(door_open=True)
        elif tool=='close_door':hypothetical.update(door_open=False)
    return ''

def _unique(pairs):
    if len(dict(pairs))!=len(pairs):raise ValueError()
    return dict(pairs)

def decode_combo(data,registry):
    if len(data)>8192:raise ValueError('文件过大，请使用 8 KB 以内的 JSON。')
    try:obj=json.loads(data.decode('utf-8-sig'),object_pairs_hook=_unique)
    except (ValueError,RecursionError):raise ValueError('请检查 JSON 编码、语法和重复字段。') from None
    if type(obj)!=dict or set(obj)!={'steps'} or type(obj['steps'])!=list or not 2<=len(obj['steps'])<=5:
        raise ValueError('只接受含 steps 的组合，需有 2 至 5 步。')
    steps=[]
    for i,raw in enumerate(obj['steps'],1):
        if type(raw)!=dict or type(raw.get('tool'))!=str:raise ValueError(f'第 {i} 步缺少工具名。')
        k=raw['tool']
        if k in ('get_state','set_view','measure'):raise ValueError(f'第 {i} 步是查询或界面操作，不能加入机器人动作组合。')
        if k not in registry or k not in (*LABELS,'navigate'):
            raise ValueError(f'第 {i} 步未在办公室注册。导入不能新增搬箱等动作。')
        param={'navigate':'target'}.get(k)
        keys={'tool',param} if param else {'tool'}
        if set(raw)!=keys:raise ValueError(f'第 {i} 步参数不符，不能附加脚本或提示词。')
        t=raw.get(param,'')
        if param and (type(t)!=str or t not in PLACES):
            raise ValueError(f'第 {i} 步的目标地点不可用。')
        if t=='box':raise ValueError('前往搬箱台需单独导航，不能加入动作组合。')
        steps.append((k,t))
    return tuple(steps)

def load_combo(path,registry):
    p=Path(path)
    if p.suffix.lower()!='.json' or not p.is_absolute() or p.drive.startswith('\\\\') or ':' in p.name:
        raise ValueError('请选择本机 JSON 文件。')
    if os.name=='nt' and ctypes.windll.kernel32.GetDriveTypeW(p.anchor)!=3:
        raise ValueError('仅接受本地固定磁盘。')
    for parent in (*reversed(p.parents),p):
        info=parent.lstat()
        if parent.is_symlink() or getattr(info,'st_file_attributes',0)&1024:raise ValueError('不能导入链接或重定向文件。')
    if not stat.S_ISREG(info.st_mode):raise ValueError('请选择普通 JSON 文件。')
    with p.open('rb') as f:return decode_combo(f.read(8193),registry)

def catalog(target,registry,s,combinations=(),*,enabled=True,busy=False,failed=False):
    items=[]
    def add(key,title,path,hint,example='',reason='',status=None):
        items.append(Item(key,title,path,reason or hint,status or (WAIT if reason else READY),example))
    if target=='real':
        add('execute','真机动作','未开放','未核验独占权、动作中止和急停链',status=ABSENT)
    if target=='office':
        active=s.get('active_tool','') if not failed and not s.get('stopped') else ''
        if active not in registry:active=''
        lock=('连接异常，需重置办公室' if failed else '正在加载办公室' if not s else
              '等待本轮结束' if busy or active else '开启 AI 后可发送例句' if not enabled else '')
        rows=[('lift','提起果篮','仿真夹具','在果篮桌旁看清提梁后提起','提起果篮'),
              ('place','放回果篮','仿真夹具','在果篮桌旁持篮，放回前需头部看清','把果篮放回桌上'),
              ('navigate','前往指定地点','引导轨迹','沿预设路线移动','回到果篮桌旁' if s.get('at_fridge') else '去冰箱前'),
              ('open','打开冰箱门','仿真探头','在冰箱前看清门后推开','打开冰箱门' if s.get('at_fridge') else '走到冰箱前再开门'),
              ('close_door','关闭冰箱门','仿真探头','在冰箱旁，头部看清打开的门后再关','关上冰箱门'),
              ('raise_right_arm','抬右臂并回位','SDK2 回环','桌旁空手 · 发送时再建立通信','抬一次右臂再回位'),
              ('wave','挥手致意','SDK2 回环','果篮桌旁空手待命，挥手后回位','挥手致意后回位')]
        if 'carry_box' in registry:
            rows.insert(3,('carry_box','搬运纸箱','双掌引导','仅搬箱台条码纸箱，伸手前再看一次','搬运纸箱'))
        for k,name,path,hint,example in rows:
            if k not in registry:
                if k in ('wave','close_door','place'):continue
                if registry:add(k,name,path,'当前办公室未加载该工具',status=ABSENT)
                continue
            if active==k:
                add(k,name,path,'正在执行，结果以本轮回执为准',status=ACTIVE)
                continue
            why=blocked((k,''),s,'navigate' in registry)
            if k=='navigate' and not why:
                if s.get('station_supported') and not s.get('held') and not s.get('at_box_station'):
                    example='空手去搬箱台'
                hint='预设路线 · 可带篮返回果篮桌' if s.get('at_fridge') else '预设路线 · 可带篮前往冰箱' if s.get('at_table') else hint
            add(k,name,path,hint,example,why or lock)
        for i,steps in enumerate(combinations,1):
            if not all(k in registry for k,t in steps):continue
            prompt='，再'.join(phrase(step) for step in steps)
            add('combo'+str(i),'组合 '+str(i),'仅填例句',prompt,prompt,combination_reason(steps,s) or lock)
    if target=='office' and 'carry_box' not in registry:add('box','搬运纸箱','未接入','尚未通过头部视野和搬运复核。',status=ABSENT)
    return items
