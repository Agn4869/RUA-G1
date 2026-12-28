"""API-only conversation and tool loop. The GUI owns session lifetime and local controls."""
from dataclasses import replace
import time
import agent_api
from backend import Update

MAX_TOOLS=8

def adapter(scene):
    if scene=='office':
        from office_intent import office_tools,office_observe,office_execute
        return office_tools,office_observe,office_execute
    if scene=='sim':
        from backend import sim_tools,sim_observe,sim_execute
        return sim_tools,sim_observe,sim_execute
    if scene=='sdk':
        from native.desk_sdk import sdk_tools,sdk_observe,sdk_execute
        return sdk_tools,sdk_observe,sdk_execute
    raise ValueError()

def office_result(tool,args,result,before,after):
    from office_feedback import review
    return review(tool,args,result,before,after)

def tool_label(tool,args):
    if tool=='navigate':return '前往'+{'fridge':'冰箱','table':'果篮桌','box':'搬箱台'}.get(args.get('target'),'未知位置')
    return {'wave':'挥手致意并回位','place':'放回果篮','close_door':'关闭冰箱门','measure':'测量目标距离','carry_box':'搬运纸箱','lift':'提起果篮','open':'打开冰箱门','raise_right_arm':'抬右臂并回位','get_state':'查看状态','set_view':'切换视角'}.get(tool,tool)

def channel(tool):
    return {'wave':'SDK2 回环','place':'本地夹具','close_door':'本地探头','measure':'头部同帧深度','carry_box':'本地双掌引导','lift':'本地夹具','open':'本地探头','raise_right_arm':'SDK2 回环','get_state':'本地读取','set_view':'本机视角'}.get(tool,'本地引导')

def run_turn(session,scene,text,emit,*,available=True):
    try:return _turn(session,scene,text,emit,available=available)
    finally:
        if scene=='office':
            session.permit=None
            session.decision_binding=None
            session.requested=()

def _turn(session,scene,text,emit,*,available=True):
    """Emit only provider answers, traceable receipts or explicit local faults."""
    post=getattr(session,'report',lambda *a,**kw:None)
    trace=[]
    steps=[]
    calls=0
    api_ok=0
    real=scene in ('real','off') or not session.simulated
    if real:scene='real' if scene!='off' else 'off'
    history=[] if real else list(getattr(session,"memory",[]))
    def receipt(answer,tag):
        if session.closed.is_set():return
        summary=f'{tag} · API 成功 {api_ok} 次'
        if tag=='模型回复':
            post('answer','模型答复' if steps else '仅答复 · 无动作',answer if not real else '文字答复已返回。',summary)
        else:post('stopped' if tag=='已中止' else 'failed',tag,answer,summary)
        emit(Update(None,None,'',answer=answer,evidence=(summary,*trace)))
    def cancelled():
        if session.closed.is_set():
            if scene=='sdk':emit(Update(None,None,'SDK2 已断开',answer='SDK2 接收端断开，动作结果未知。请重置模拟。',failed=True,evidence=(f'连接中断 · API 成功 {api_ok} 次',*trace)))
            return True
        if session.cancel.is_set():
            receipt('已停止本轮，不再下发动作。请以最后的仿真反馈为准。','已中止')
            return True
        return False
    def progress(label):
        emit(Update(None,None,'',progress=label))
    def render(update):
        if not session.closed.is_set():
            emit(replace(update,answer='') if update.answer else update)
    def audit(**data):
        observer=getattr(session,'tool_audit',None)
        if observer:observer(data)
    if cancelled():return
    tools={}
    observation={}
    if not real and available:
        try:
            describe,observe,execute=adapter(scene)
            tools=describe(session)
            observation=observe(session)
            if observation.get('ok') is False:tools={}
        except Exception:
            available=False
            tools={}
    if not available and not real:observation={'available':False}
    allow=bool(tools)
    from office_policy import Permit,check,key,validate
    scope_needed=scene=='office' and allow
    if scene=='office':
        session.permit=Permit(())
        session.requested=()
    correction_used=False
    while not cancelled():
        calls+=1
        progress('核对执行结果' if steps else '正在理解请求')
        start=time.monotonic()
        if cancelled():return
        try:
            purpose='提交上一步回执及新观测' if steps else ('仅发送本次文字' if real else '发送本轮问题与仿真状态')
            if scope_needed:purpose='核对本轮明确要求的动作，不提供地图或工具建议'
            post('api_request',f'第 {calls} 次请求',purpose,'正在准备，尚未确认发送。')
            def http(phase,title,summary,detail):
                post(phase,title,summary,f'第 {calls} 次 · '+purpose+'。'+detail)
            with agent_api.trace(http):
                if scope_needed:
                    raw=agent_api.choose(text,history,scene,{}, {},[],allow_actions=False,permissions=True)
                    actions=validate(raw)
                else:
                    offered,packet=tools,observation
                    if scene=='office':
                        from office_guide import exposed
                        offered,packet=exposed(tools,session,observation,steps,MAX_TOOLS)
                        session.decision_binding=(packet['guide']['source_frame'],packet['guide']['base_epoch'])
                    choice=agent_api.choose(text,history,scene,offered,packet,steps,allow_actions=allow and bool(offered))
        except Exception as exc:
            if cancelled():return
            code=exc.code if isinstance(exc,agent_api.AgentError) else 'transport'
            why={'input':'请求内容无法安全发送，未调用 API。','config':'模型配置不可用，请检查 AI 设置。',
                 'transport':'API 请求失败，请检查连接和配置。','format':'模型返回格式不符合要求。'}[code]
            trace.append(f'第 {calls} 次 · '+why)
            audit(event='error',code=code,requested=getattr(exc,'requested',False),returned=getattr(exc,'returned',False))
            tail='未执行动作。' if not steps else '已停止后续操作。最近回执为“'+steps[-1]['result']['message']+'”'
            return receipt(why+tail,'API 未完成')
        api_ok+=1
        if scope_needed:
            scope_needed=False
            if cancelled():return
            try:
                observation=observe(session)
            except Exception:
                return receipt('无法获取当前观测，暂不执行。','观测未通过')
            session.requested=actions
            session.permit=Permit(actions)
            head=observation.get('head_check',{})
            info=f'头部帧 {head.get("seq",0)} · '+head.get('note','无当前观测')
            label=' → '.join(actions) or '只读或对话'
            trace.extend([label,info])
            names=[tool_label('navigate',{'target':a[9:]}) if a.startswith('navigate_') else tool_label(a,{}) for a in actions]
            post('decision','请求解析','模型识别任务 · '+'、'.join(names) if names else '模型未识别到动作授权',label)
            post('scope','本轮动作范围',label,info)
            audit(event='scope',actions=actions,head=head)
            reason=check(actions,head)
            if 'navigate_box' in actions and len(actions)>1 and not reason:
                reason='搬箱台路线仅支持单独导航，暂不执行。'
            if reason:
                session.permit=Permit(())
                post('denied','未下发动作',reason,info)
                return receipt(reason,'观测未通过')
            observation['requested_actions']=list(actions)
            continue
        tool,args=choice['tool'],choice['args']
        elapsed=round(time.monotonic()-start,2)
        if tool!='answer' and (not allow or tool not in tools):
            return receipt('模型选择了不可用工具，已禁止执行。','工具拒绝')
        trace.append(f'API {calls} · {elapsed:g} 秒 · '+('直接回答' if tool=='answer' else tool+' '+', '.join(k+'='+v for k,v in args.items())))
        audit(event='api',tool=tool,args=args,elapsed=elapsed)
        if cancelled():return
        if tool=='answer':
            post('decision','模型返回答复','模型已根据回执作答' if steps else '模型选择直接答复','未选择新工具。')
            answer=choice['answer']
            if scene=='office' and session.permit.pending and (not steps or steps[-1]['result']['ok']):
                answer='本轮没有完成全部要求，未取得剩余动作的执行回执。'
            if scene=='office' and steps:
                from office_feedback import MOTION,ARM
                guided=[x for x in steps if x['tool'] in MOTION+ARM]
                if guided and steps[-1]['result']['ok'] and not session.permit.pending:
                    # Do not let a free-form summary promote partial visual evidence to a grasp.
                    measurements=[x['result']['message'] for x in steps if x['tool']=='measure' and x['result']['ok']]
                    answer=''.join(measurements[-1:])+''.join(x['result']['message'] for x in guided)
                elif correction_used and session.requested and steps[-1]['result']['ok']:
                    answer=steps[-1]['result']['message']+'本轮动作已取消。'
            if steps and not steps[-1]['result']['ok']:
                answer=steps[-1]['result']['message']
                if steps[-1]['result'].get('code')!='LIDAR_STOP' and not answer.startswith('当前视野'):answer='未确认完成。'+answer
                post('failed','以实际回执为准',answer,'未采用可能与回执冲突的模型总结。')
            if not real:
                session.memory=(history+[dict(role='user',content=text),dict(role='assistant',content=answer)])[-8:]
            return receipt(answer,'模型回复')
        step=len(steps)+1
        title=tool_label(tool,args)
        route=channel(tool)
        command=tool+'('+', '.join(k+'='+str(v) for k,v in args.items())+')'
        post('decision','工具选择','模型选择'+title,command)
        def event(phase,summary,detail=''):
            post(phase,title,summary,detail,step)
        event('selected',route+' · 等待执行',f'模型第 {calls} 次选择 {command}，耗时 {elapsed:g} 秒。')
        if cancelled():return
        progress(title)
        if scene=='office':
            if tool not in ('get_state','set_view','measure') and (not session.permit.pending or key(tool,args)!=session.permit.pending[0]):
                session.permit=Permit(())
                event('denied','未下发 · 动作超出本轮范围',command)
                return receipt('模型选择的动作与本轮要求不符，未继续执行。','工具拒绝')
            if tool not in offered:
                event('denied','本轮观测不允许此工具。',command)
                return receipt('当前观测不支持这一步，未执行。','工具拒绝')
            session.action_event=event
            if tool not in ('raise_right_arm','wave'):event('sending','向办公室工作线程提交请求。',command)
        before=observation
        try:
            result=execute(session,tool,args,render)
            if not isinstance(result,dict) or type(result.get('ok'))!=bool or not isinstance(result.get('message'),str):
                raise ValueError()
        except Exception:
            result=dict(ok=False,message='工具没有返回可靠回执，结果未知。')
        if session.closed.is_set():
            cancelled()
            return
        try:
            observation=observe(session)
            if observation.get('ok') is False:allow=False
        except Exception:
            observation={'available':False}
            allow=False
        if scene=='office' and before.get('source')=='office' and not session.cancel.is_set():
            local=result
            result=office_result(tool,args,local,before,observation)
            if tool not in ('measure','get_state','set_view'):
                label='场景评估（仅供查看）' if tool not in ('wave','raise_right_arm') else 'SDK2 仿真记录'
                result['evidence']=[label+' · '+local['message'],*local.get('evidence',())]
                result['evidence'].append('机器人观测 · '+result['message'])
        retry_read=False
        if scene=='office':
            if not result['ok']:
                session.permit=Permit(())
                retry_read=(not correction_used and tool=='measure' and result.get('code')=='STALE_FRAME'
                            and observation.get('available',True) and bool(observation.get('head_check',{}).get('visible')))
                result['retry_read']=retry_read
                correction_used=correction_used or retry_read
            observation['requested_actions']=list(session.permit.pending)
        evidence=list(result.get('evidence',[]))
        status=result.get('phase','feedback' if result['ok'] else 'unknown')
        summary=result['message']
        if result['ok'] and result.get('changed') and tool in ('lift','open','navigate') and evidence:
            summary=result['message']
        if session.cancel.is_set():
            status='stopped'
            summary='已中止，未确认本步达成。'
            result['ok']=False
        if tool=='raise_right_arm' and result['ok']:
            summary=f"发送 {result['sent']} · 接收 {result['received']} · 右肩已回位"
        event(status,summary,'\n'.join([result['message'],*evidence]))
        trace.append(('已确认 · ' if result['ok'] else '未确认 · ')+result['message'])
        trace.extend(str(item)[:200] for item in result.get('evidence',())[:6])
        audit(event='feedback',tool=tool,ok=result['ok'],message=result['message'])
        # Do not forward internal logs, paths, identifiers or transport metadata.
        public={k:result[k] for k in ('ok','message','changed','code','sent','received','applied','released','max_state_error_rad','return_error_rad','start_rad','peak_rad','end_rad','cycles','yaw_rad','frame','base_epoch','target','u','v','z_m','range_m','point_m','coord_frame','retry_read') if k in result}
        if scene=='office':public['channel']=route
        steps.append(dict(tool=tool,args=args,result=public))
        if cancelled():return
        allow=allow and (result['ok'] or retry_read) and len(steps)<MAX_TOOLS
        if correction_used and not retry_read:allow=False
        if not allow:tools={}
