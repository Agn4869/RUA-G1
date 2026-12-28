import ai_settings as ai
import win32cred as wc

class Store(ai.CredentialStore):
    def read(self,target):
        try:
            raw=wc.CredRead(target,wc.CRED_TYPE_GENERIC,0)['CredentialBlob']
            if isinstance(raw,str):return raw
            return raw.decode('utf-16-le' if b'\0' in raw else 'utf8')
        except Exception as e:
            if getattr(e,'winerror',None)==1168:return None
            raise ai.SettingsError('无法读取 Windows 凭据') from None
    def write(self,target,text):
        try:
            wc.CredWrite(dict(Type=wc.CRED_TYPE_GENERIC,TargetName=target,UserName='RUA-Desk',
                              CredentialBlob=text,Persist=wc.CRED_PERSIST_LOCAL_MACHINE),0)
        except Exception:
            raise ai.SettingsError('Windows 凭据未能保存') from None

ai._store=Store()
import json
_original=ai._call

def stream_call(cfg,key,prompt,packet=None,schema=None,image=None,timeout=35):
    if cfg.base_url!='https://figure.jiangsuocean.cn/v1' or cfg.protocol!='responses':
        return _original(cfg,key,prompt,packet,schema,image,timeout)
    key=ai._valid_key(key)
    if packet is not None:prompt+='\n'+json.dumps(packet,ensure_ascii=False,allow_nan=False)
    if image is not None:
        uri='data:image/jpeg;base64,'+ai.base64.b64encode(image).decode('ascii')
        prompt=[dict(type='input_text',text=prompt),dict(type='input_image',image_url=uri)]
    body=dict(model=cfg.model,stream=True,store=False,instructions='Answer the user request.',input=[dict(role='user',content=prompt)])
    if schema is not None:
        body['text']=dict(format=dict(type='json_schema',name='rua',strict=True,schema=schema))
    conn=ai.http.client.HTTPSConnection('figure.jiangsuocean.cn',timeout=timeout)
    try:
        conn.request('POST','/v1/responses',json.dumps(body,ensure_ascii=False).encode(),
                     {'Authorization':'Bearer '+key,'Content-Type':'application/json','Accept':'text/event-stream'})
        ai._http_event('sent')
        r=conn.getresponse()
        ai._http_event('result',r.status)
        if r.status!=200:raise ai.SettingsError(f'请求失败（HTTP {r.status}）')
        left=1048576
        while left>0:
            line=r.readline(left+1)
            left-=len(line)
            if not line or left<0:break
            if not line.startswith(b'data:'):continue
            data=line[5:].strip()
            if data==b'[DONE]':break
            event=json.loads(data)
            if event.get('type')=='response.completed':
                obj=event['response']
                text=''.join(c['text'] for m in obj['output'] if m.get('type')=='message' for c in m['content'] if c.get('type')=='output_text').strip()
                if obj.get('status')=='completed' and text and key not in text:return text
                break
        raise ai.InvalidReply('流式回复不完整或无效')
    except ai.SettingsError:raise
    except Exception:raise ai.SettingsError('读取流式回复失败') from None
    finally:conn.close()

ai._call=stream_call

