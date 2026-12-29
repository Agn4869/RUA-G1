"""Shared position stages. Also included in the isolated SDK worker."""
PRE_GRASP = (400,760,200,200,200,200)

def hand_stages(start,axis,value,pre_grasp=False):
    if type(axis)!=int or not -1<=axis<6 or type(value)!=int or not 0<=value<=1000:
        raise ValueError("手部目标超出范围")
    if pre_grasp:
        if axis!=-1 or value!=0:raise ValueError("预抓握参数无效")
        # Clear the thumb before rotating it and curling the four fingers.
        safe=min(start[0],PRE_GRASP[0])
        return [[safe]+start[1:], [safe,start[1],0,0,0,0],
                [safe,PRE_GRASP[1],0,0,0,0], list(PRE_GRASP)]
    if axis>=0:
        goal=start.copy()
        goal[axis]=value
        return [goal]
    first=min(start[0],value)
    return [[first]+start[1:], [first]+[value]*5, [value]*6]
