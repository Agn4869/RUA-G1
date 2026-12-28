"""Recognize a request for one draft. Never authorizes execution."""
import re

_PREFIX = re.compile(r"^AI\s*单步[：:\s]*", re.I)
_ARM = r"(?:双手|双掌|双臂|两只手|两手|两个手|左右手|[左右][手臂掌])"
_MOVE = r"(?:靠近|靠拢|接近|移到|移动到|放到|伸到|张开|合拢|抬高|抬起|抬升|下移|上移|前移|后移|向前伸|往前伸)"
_COMMAND = re.compile(r"^(?:请|先|帮我|麻烦|让机器人|让G1|让|把|将|用|慢慢|轻轻)*"
                      + _ARM + r"(?:慢慢|轻轻|先|再|同时|分别|稍微|一起)*" + _MOVE)
_EXCLUDE = re.compile(r"预演|仿真|定位|观察|识别|只看|不动|不要|别|取消|停止|急停|释放|能否|是否|为什么|怎么|吗|么|[?？]|execute_grasp")

def step_instruction(text):
    text = text.strip()
    prefix = _PREFIX.match(text)
    if prefix:
        return text[prefix.end():].strip()
    compact = "".join(text.split())
    if not _EXCLUDE.search(compact) and _COMMAND.match(compact):
        return text
    return None

def live_intent(text):
    """Route task requests before the generic object and direction keywords."""
    t = "".join(text.split())
    if _EXCLUDE.search(t):
        return "observe"
    if _PREFIX.match(t):
        return "adjust"
    if re.search(r"(微调|[+-]?\d+(?:\.\d+)?(?:度|°|厘米|毫米|cm|mm)|(?:向|往)[上下左右前后](?:移|一点|一些|挪))",t,re.I):
        return "adjust"
    if re.search(r"((?:去找|寻找|找一下|找找).+|继续靠近|五阶段抓放|分阶段抓放|抓放|抓取|试提|双掌夹|合拢|松手回位|搬运|放进|放入|抓可乐|继续$|下一步$|下一阶段$)",t):
        return "grasp"
    if re.search(r"可乐|罐子|罐体",t) and re.search(r"靠近|移到|接近|伸到|抓|夹",t):
        return "grasp"
    if step_instruction(text) or re.search(r"(?:手|掌|臂).*(?:向|往)[上下左右前后]",t):
        return "adjust"
    return "observe"
