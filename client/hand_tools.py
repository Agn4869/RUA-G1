"""Typed Revo 2 tools. The planner returns requests, never code or motor packets."""
import ast
import math
import re
from dataclasses import dataclass

SIDES = {"left":"左手","right":"右手","both":"双手"}
AXES = ("thumb","thumb_rotation","index","middle","ring","pinky")
LABELS = ("拇指弯曲","拇指旋转","食指","中指","无名指","小指")
# Provisional approach posture in SDK position units, not a force command.
from hand_motion import PRE_GRASP

@dataclass(frozen=True)
class Call:
    tool: str
    side: str
    finger: str = "none"
    percent: float = 0

    def __post_init__(self):
        validate(self)

    @property
    def sides(self):
        return ("left","right") if self.side=="both" else (self.side,)

    @property
    def label(self):
        if self.tool=="hand_set_finger":
            verb=f"{LABELS[AXES.index(self.finger)]}至行程 {self.percent:g}%"
        elif self.tool=="hand_close":
            verb=f"闭合 {self.percent:g}%"
        else:
            verb={"hand_open":"全张","hand_pre_grasp":"预抓握（试验姿态）",
                  "hand_get_state":"读取状态","hand_stop":"停止"}[self.tool]
        return SIDES[self.side]+" · "+verb

    def command(self,side,base):
        if side not in self.sides or self.tool in ("hand_stop","hand_get_state"):
            raise ValueError("不支持的手部操作")
        axis=AXES.index(self.finger) if self.tool=="hand_set_finger" else -1
        cmd=dict(tool=self.tool,side=side,base=list(base),axis=axis,value=round(self.percent*10))
        if self.tool=="hand_pre_grasp":cmd["pre_grasp"]=True
        return cmd

def hand_open(side):return Call("hand_open",side)
def hand_pre_grasp(side):return Call("hand_pre_grasp",side)
def hand_close(side,percent):return Call("hand_close",side,percent=percent)
def hand_set_finger(side,finger,percent):return Call("hand_set_finger",side,finger,percent)
def hand_get_state(side):return Call("hand_get_state",side)
def hand_stop(side):return Call("hand_stop",side)

TOOLS={f.__name__:f for f in (hand_open,hand_pre_grasp,hand_close,hand_set_finger,hand_get_state,hand_stop)}

def validate(call):
    if (not isinstance(call.tool,str) or not isinstance(call.side,str) or
            call.tool not in TOOLS or call.side not in SIDES):
        raise ValueError("请指定 left、right 或 both")
    if type(call.percent) not in (int,float) or not 0<=call.percent<=100 or not math.isfinite(call.percent):
        raise ValueError("百分比范围为 0–100")
    if call.tool not in ("hand_close","hand_set_finger") and call.percent!=0:
        raise ValueError("该动作不接受百分比")
    if call.finger not in (AXES if call.tool=="hand_set_finger" else ("none",)):
        raise ValueError("手指参数无效")
    return call

def parse(text):
    # Only literal positional arguments, no attribute access, evaluation or imports.
    try:
        node=ast.parse(text,mode="eval").body
        if not isinstance(node,ast.Call) or not isinstance(node.func,ast.Name) or node.keywords:
            raise ValueError
        fn=TOOLS[node.func.id]
        return fn(*(ast.literal_eval(x) for x in node.args))
    except (SyntaxError,TypeError,KeyError,ValueError,OverflowError,RecursionError):
        raise ValueError('指令格式有误。例如 hand_close("left", 60)，百分比范围 0–100。') from None

def schema():
    props={"tool":{"type":"string","enum":list(TOOLS)},
           "side":{"type":"string","enum":list(SIDES)},
           "finger":{"type":"string","enum":["none",*AXES]},
           "percent":{"type":"number","minimum":0,"maximum":100}}
    return {"type":"object","additionalProperties":False,"required":["route","steps"],
            "properties":{"route":{"type":"string","enum":["hand","general","coordinated","clarify"]},"steps":{"type":"array","maxItems":6,"items":{
                "type":"object","additionalProperties":False,"properties":props,"required":list(props)}}}}

PROMPT="""根据完整语义选择 route。机器人有强脑 Revo 2 灵巧手。
hand 表示单独控制或读取灵巧手。例如“握左手”是让机器人自己左手握拳，“把左边五根都伸直”是左手全张。明确要求握拳、闭合或握紧且未给程度时为100%。
coordinated 表示指定单侧手臂与灵巧手配合抓取实物，例如“右手抓取篮子”。steps 必须为空，由视觉任务逐步规划，不得拆成单独握拳或仅移臂。
general 表示其他明确任务，如观察环境、移动手臂、关节预演、拿物体放入容器，steps 必须为空。涉及与人握手、手臂和单独手指混合控制、含糊的手部请求或不支持的动作，使用 clarify 且 steps 为空，不转给整机。
仅 route 为 hand 时把用户明确要求的灵巧手动作翻译为工具列表，按用户要求的先后顺序，最多6步。
side 必须明确为 left 左手、right 右手或 both 双手。手部侧别不明、否定、歧义或无法完整表达时用 clarify。询问手部状态可用 hand_get_state。
hand_open 全张。hand_pre_grasp 拇指对掌、四指预弯。hand_close 的 percent 是闭合度，0全张100握拳，开度需用100减开度。
hand_set_finger 的 percent 是指定轴行程，thumb 拇指弯曲，thumb_rotation 拇指旋转，index 食指，middle 中指，ring 无名指，pinky 小指。
hand_get_state 读取状态。hand_stop 停止，单独调用。未用参数填 finger=none 和 percent=0。不要补充用户未要求的动作。
不接受力、电流、速度、持续时间、循环次数或自定义程序。"""

def infer(transport,text):
    reply=transport(PROMPT,{"instruction":text},schema())
    if not isinstance(reply,dict) or set(reply)!={"route","steps"} or not isinstance(reply["steps"],list):
        raise ValueError("工具计划格式异常")
    steps=reply["steps"]
    if reply["route"]=="coordinated" and not steps:return "coordinated"
    if reply["route"]=="general" and not steps:return None
    if reply["route"]!="hand" or not 1<=len(steps)<=6:raise ValueError("请明确左右手、动作和所需百分比，最多 6 步。")
    if any(not isinstance(s,dict) or set(s)!={"tool","side","finger","percent"} for s in steps):
        raise ValueError("工具参数不完整")
    calls=[Call(**s) for s in steps]
    both=bool(re.search(r"双手|两只手|左右手|两手|双侧|both",text,re.I))
    for c in calls:
        if not both:
            for side in c.sides:
                if not re.search("左|left" if side=="left" else "右|right",text,re.I):
                    raise ValueError("动作侧别不明确，请指定左手、右手或双手。")
        if c.tool=="hand_stop" and len(calls)!=1:raise ValueError("停止需要单独发送。")
    return calls

def immediate(text):
    t=re.sub(r"[\s，。！!]+","",text)
    side="both" if re.search("双手|两只手|左右手",t) else "left" if "左" in t else "right" if "右" in t else None
    if re.fullmatch(r"(?:停止|停下|停一下|停)(?:左手|右手|双手|灵巧手|手指|两只手)|(?:左手|右手|双手|灵巧手|手指|两只手)(?:停止|停下|停一下|停)",t):
        return hand_stop(side or "both")
    if re.fullmatch(r"(?:读取|查看|查询|看看)?(?:左手|右手|双手|灵巧手|两只手)(?:的)?(?:状态|反馈|电流|位置)",t):
        return hand_get_state(side or "both")
    if text.startswith("hand_"):return parse(text)
    return None
