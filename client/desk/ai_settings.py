"""Private RUA Desk model settings. No desktop or robot connection on import."""
from dataclasses import dataclass, asdict
import base64
import hashlib
import http.client
import ipaddress
import json
import re
import threading
from urllib.parse import urlsplit
from agent_api import _http_event

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QComboBox, QDialog, QHBoxLayout, QLabel, QLineEdit,
                             QPushButton, QVBoxLayout, QFrame)


class SettingsError(Exception):
    """Messages must exclude credentials, authorization headers and image payloads."""


class InvalidReply(SettingsError):
    format_error=True


def normalize(url):
    url=url.strip()
    if not url.isascii() or re.search(r'[\s\\?#@\x00-\x1f\x7f]',url):
        raise SettingsError('请使用不含账号、参数或片段的完整地址。')
    try:
        p=urlsplit(url)
        host=p.hostname or ''
        port=p.port
    except ValueError:
        raise SettingsError('请检查服务地址和端口。') from None
    if not host or port==0 or p.netloc.endswith(':') or not re.fullmatch('[a-z0-9.:-]+',host):
        raise SettingsError('请检查服务地址和端口。')
    try:
        loopback=ipaddress.ip_address(host).is_loopback
    except ValueError:
        loopback=False
    if not (p.scheme=='https' or (p.scheme=='http' and loopback)):
        raise SettingsError('请使用 HTTPS，只有本机回环地址支持 HTTP。')
    if ':' in host:host='['+host+']'
    if port and port!=(443 if p.scheme=='https' else 80):host+=':'+str(port)
    path=p.path.rstrip('/')
    if path and (not re.fullmatch('(/[a-zA-Z0-9_.~-]+)+',path) or any(x in ('.','..') for x in path.split('/'))):
        raise SettingsError('请检查地址中的路径。')
    if path.endswith(('/chat/completions','/responses')):
        raise SettingsError('请只填 Base URL，去掉末尾的接口名称。')
    if not path.endswith('/v1'):path+='/v1'
    return p.scheme+'://'+host+path


@dataclass(frozen=True)
class Config:
    base_url:str
    model:str
    protocol:str
    def __post_init__(self):
        object.__setattr__(self,'base_url',normalize(self.base_url))
        if not self.model or len(self.model)>180 or not self.model.isprintable() or self.model!=self.model.strip():
            raise SettingsError('请填写模型名称。')
        if self.protocol not in ('chat','responses'):
            raise SettingsError('请选择支持的接口。')


_PREFIX='RUA-Desk/G1/AI/v1/'
_ACTIVE=_PREFIX+'active'
_lock=threading.RLock()


class CredentialStore:
    def read(self,target):
        try:
            import win32cred as wc
            blob=wc.CredRead(target,wc.CRED_TYPE_GENERIC,0)['CredentialBlob']
            return blob.decode('utf-8') if isinstance(blob,bytes) else blob
        except Exception as e:
            if getattr(e,'winerror',None)==1168:return None
            raise SettingsError('无法读取 Windows 凭据，请检查本机权限。') from None

    def write(self,target,text):
        try:
            import win32cred as wc
            wc.CredWrite(dict(Type=wc.CRED_TYPE_GENERIC, TargetName=target,
                              UserName='RUA-Desk',CredentialBlob=text.encode('utf-8'),
                              Persist=wc.CRED_PERSIST_LOCAL_MACHINE),0)
        except Exception:
            raise SettingsError('Windows 凭据未能保存，请检查权限或密钥长度。') from None

    def remove(self,target):
        try:
            import win32cred as wc
            wc.CredDelete(target,wc.CRED_TYPE_GENERIC,0)
        except Exception as e:
            if getattr(e,'winerror',None)!=1168:
                raise SettingsError('无法清除 Windows 凭据。') from None


_store=CredentialStore()


def load_config():
    with _lock:
        raw=_store.read(_ACTIVE)
        if raw is None:return None
        try:return Config(**json.loads(raw))
        except Exception:
            raise SettingsError('已保存的设置无法读取，未使用其他服务。') from None


def _target(cfg):
    return _PREFIX+'key/'+hashlib.sha256(cfg.base_url.encode('ascii')).hexdigest()


def _valid_key(s):
    if not isinstance(s,str) or not re.fullmatch(r'[!-~]{1,2400}',s):
        raise SettingsError('请填写此地址的 API Key。')
    return s


def _saved_key(cfg):
    with _lock:
        saved=load_config()
        if saved is None or saved.base_url!=cfg.base_url:
            raise SettingsError('地址已变更，请填写对应的 API Key。')
        return _valid_key(_store.read(_target(cfg)))


def save_config(cfg,key=''):
    with _lock:
        old=load_config()
        key=_valid_key(key) if key else _saved_key(cfg)
        target=_target(cfg)
        prev=_store.read(target)
        _store.write(target,key)
        try:_store.write(_ACTIVE,json.dumps(asdict(cfg),ensure_ascii=False))
        except SettingsError:
            if prev is None:_store.remove(target)
            else:_store.write(target,prev)
            raise
        if old and _target(old)!=target:_store.remove(_target(old))


def clear_config():
    with _lock:
        cfg=load_config()
        if cfg:_store.remove(_target(cfg))
        _store.remove(_ACTIVE)


def api_detail(value,key):
    if isinstance(value,dict):
        value=value.get("error",value)
        if isinstance(value,dict):
            value=" · ".join(str(value[k]) for k in ("type","code","param","message","detail") if value.get(k)) or str(value)
    text=str(value).replace(key,"[REDACTED]")
    text=re.sub(r"(?i)bearer\s+\S+|sk-[a-z0-9_-]{8,}|data:image/[^ ]+", "[REDACTED]",text)
    return " ".join(text.split())[:800]


def _call(cfg,key,prompt,packet=None,schema=None,image=None,timeout=35):
    """One HTTPS request. No redirects, retries, cookies, proxies or logged bodies."""
    key=_valid_key(key)
    u=urlsplit(cfg.base_url)
    chat=cfg.protocol=='chat'
    body={'model':cfg.model,'stream':False}
    if packet is not None:prompt+='\n'+json.dumps(packet,ensure_ascii=False,allow_nan=False)
    if image is not None:
        uri='data:image/jpeg;base64,'+base64.b64encode(image).decode('ascii')
        prompt=[{'type':'text','text':prompt},{'type':'image_url','image_url':{'url':uri}}] if chat else [
            {'type':'input_text','text':prompt},{'type':'input_image','image_url':uri}]
    content=[{'role':'user','content':prompt}]
    if chat:body['messages']=content
    else:body.update(input=content,store=False)
    if schema is not None:
        spec={'name':'rua_intent','schema':schema,'strict':True}
        if chat:body['response_format']={'type':'json_schema','json_schema':spec}
        else:body['text']={'format':{'type':'json_schema',**spec}}
    conn=None
    try:
        cls=http.client.HTTPSConnection if u.scheme=='https' else http.client.HTTPConnection
        conn=cls(u.hostname,u.port,timeout=timeout)
        conn.request('POST',u.path+('/chat/completions' if chat else '/responses'),
                     json.dumps(body,ensure_ascii=False).encode('utf-8'),
                     {'Authorization':'Bearer '+key,'Content-Type':'application/json','Accept':'application/json'})
        _http_event("sent")
        response=conn.getresponse()
        _http_event("result",response.status)
        if response.status!=200:
            raw=response.read(8192).decode("utf8","replace")
            try:
                raw=json.loads(raw)
            except ValueError:
                pass
            raise SettingsError(f"HTTP {response.status} · {api_detail(raw,key) or '无错误正文'}")
        data=response.read(1048577)
        if len(data)>1048576:raise InvalidReply('响应过大，已停止。')
        obj=json.loads(data)
        if isinstance(obj,dict) and obj.get("error"):
            raise SettingsError("HTTP 200 · "+api_detail(obj,key))
        if chat:
            choice=obj['choices'][0]
            if choice.get('finish_reason') not in (None,'stop'):
                raise InvalidReply("finish_reason · "+api_detail(choice["finish_reason"],key))
            text=choice['message']['content']
        else:
            if obj.get('status') not in (None,'completed'):
                raise InvalidReply("响应状态 · "+api_detail(obj["status"],key)+" · "+api_detail(obj.get("incomplete_details"),key))
            text=obj.get('output_text') or ''.join(c['text'] for m in obj['output'] if m.get('type')=='message'
                                                     for c in m['content'] if c.get('type')=='output_text')
        if not isinstance(text,str) or not text.strip():raise ValueError
        if key in text and len(key)>=8:raise InvalidReply('响应中含有敏感信息，已拒绝显示。')
        return text.strip()
    except SettingsError:raise
    except TimeoutError:
        raise SettingsError(f"模型接口超时（{timeout:g} 秒）") from None
    except (OSError,http.client.HTTPException) as exc:
        raise SettingsError(type(exc).__name__+" · "+api_detail(exc,key)) from None
    except Exception as exc:
        raise InvalidReply("响应解析失败 · "+type(exc).__name__+" · "+api_detail(exc,key)) from None
    finally:
        if conn:conn.close()


def ask(cfg,prompt,image=None,timeout=35):
    return _call(cfg,_saved_key(cfg),prompt,image=image,timeout=timeout)


def get_transport(*, image=None, expected=None):
    cfg=load_config()
    if expected is not None and cfg != expected:
        raise SettingsError("模型配置已变化，请重新确认。")
    if cfg is None:return None
    def run(prompt,packet,schema):
        if load_config()!=cfg:raise SettingsError('配置已变化，请重试。')
        answer=_call(cfg,_saved_key(cfg),prompt,packet,schema,image=image)
        try:
            import jsonschema
            value=json.loads(answer)
            jsonschema.validate(value,schema)
            if not isinstance(value,dict):raise ValueError
            return value
        except json.JSONDecodeError as exc:
            raise InvalidReply(f"决策 JSON 第 {exc.lineno} 行第 {exc.colno} 列 · {exc.msg}") from None
        except jsonschema.ValidationError as exc:
            raise InvalidReply(f"决策字段 {exc.json_path} · {exc.message[:320]}") from None
        except Exception as exc:
            raise InvalidReply("决策格式异常 · "+type(exc).__name__) from None
    return run


from settings_style import body, card, Picker


class SettingsDialog(QDialog):
    tested=pyqtSignal(str)
    saved=pyqtSignal()
    def __init__(self,parent=None):
        super().__init__(parent)
        self.setWindowTitle('RUA 设置')
        self.active=None
        self.testing=False
        self.errors=False
        self.key_origin=None
        outer=body(self,612,430)
        def label(layout,text,name=''):
            item=QLabel(text)
            item.setTextFormat(Qt.PlainText)
            item.setObjectName(name)
            layout.addWidget(item)
            return item
        def button(layout,title,callback,name='',stretch=0):
            b=QPushButton(title)
            b.setAutoDefault(False)
            b.setCursor(Qt.PointingHandCursor)
            b.setObjectName(name)
            b.clicked.connect(callback)
            layout.addWidget(b,stretch)
            return b
        inner=card(outer,'AI 服务','spark','未设置时沿用 Light 配置')
        inner.setSpacing(11)
        label(inner,'服务地址  ·  Base URL')
        self.address=QLineEdit()
        self.address.setPlaceholderText('https://api.example.com/v1')
        self.address.setMaxLength(800)
        inner.addWidget(self.address)
        label(inner,'密钥  ·  API Key')
        self.key=QLineEdit()
        self.key.setEchoMode(QLineEdit.Password)
        self.key.setMaxLength(2400)
        self.key.setPlaceholderText('保存在本机 Windows 凭据管理器')
        inner.addWidget(self.key)
        lower=QHBoxLayout()
        lower.setSpacing(12)
        inner.addLayout(lower)
        self.model=QLineEdit()
        self.model.setPlaceholderText('填写模型名称')
        self.protocol=Picker()
        self.protocol.addItem('Responses','responses')
        self.protocol.addItem('Chat Completions','chat')
        for title,item in [('模型名称',self.model),('接口类型',self.protocol)]:
            field=QVBoxLayout()
            field.setSpacing(6)
            lower.addLayout(field,1)
            label(field,title)
            field.addWidget(item)
        self.tip=label(inner,'测试只发送一条简短文本，不含现场数据。','tip')
        self.tip.setWordWrap(True)
        self.tip.setMinimumHeight(25)
        bottom=QHBoxLayout()
        outer.addLayout(bottom)
        self.clear_btn=button(bottom,'清除自定义设置',self.clear,'clear')
        bottom.addStretch()
        self.test_btn=button(bottom,'测试连接',self.test)
        self.save_btn=button(bottom,'保存设置',self.save,'save')
        outer.addStretch()
        self.tested.connect(self.finished_test)
        self.address.textChanged.connect(self.address_changed)
        self.key.textChanged.connect(self.key_changed)
        self.model.textChanged.connect(self.edited)
        self.protocol.currentIndexChanged.connect(self.edited)
        try:
            self.active=load_config()
            if self.active:
                self.address.setText(self.active.base_url)
                self.model.setText(self.active.model)
                self.protocol.setCurrentIndex(self.protocol.findData(self.active.protocol))
        except SettingsError as e:self.tip.setText(str(e))

    def edited(self,*args):
        self.tip.setText('测试只发送一条简短文本，不含现场数据。')

    def current_url(self):
        try:return normalize(self.address.text())
        except SettingsError:return None

    def address_changed(self,*args):
        self.edited()
        url=self.current_url()
        if self.key.text() and self.key_origin!=url:
            self.key.clear()
            self.tip.setText('服务地址已改变，请重新填写匹配的密钥。')
        saved=self.active and self.active.base_url==url
        self.key.setPlaceholderText('已保存，留空沿用原密钥' if saved else '保存在本机 Windows 凭据管理器')

    def key_changed(self,*args):
        self.edited()
        self.key_origin=self.current_url()

    def fields(self):
        cfg=Config(self.address.text(),self.model.text().strip(),self.protocol.currentData())
        if self.key.text():
            if self.key_origin!=cfg.base_url:raise SettingsError('请重新填写对应此地址的密钥。')
            return cfg,_valid_key(self.key.text().strip())
        return cfg,_saved_key(cfg)

    def save(self):
        try:
            cfg,key=self.fields()
            save_config(cfg,key)
        except SettingsError as e:
            self.tip.setText(str(e))
            return
        self.active=cfg
        self.key.clear()
        self.key.setPlaceholderText('已保存，留空沿用原密钥')
        self.tip.setText('AI 设置已保存。')
        self.saved.emit()
        if self.isWindow():self.accept()

    def clear(self):
        try:clear_config()
        except SettingsError as e:
            self.tip.setText(str(e))
            return
        self.active=None
        self.key.clear()
        self.address.clear()
        self.model.clear()
        self.protocol.setCurrentIndex(0)
        self.tip.setText('已清除自定义设置，将沿用原有 Light 配置。')
        self.saved.emit()

    def busy(self,yes):
        self.testing=yes
        for b in [self.address,self.model,self.key,self.protocol,self.test_btn,self.save_btn,
                  self.clear_btn]:
            b.setEnabled(not yes)

    def test(self):
        try:cfg,key=self.fields()
        except SettingsError as e:
            self.tip.setText(str(e))
            return
        self.tip.setText('正在测试模型连接…')
        self.busy(True)
        def job():
            try:
                _call(cfg,key,'Reply with OK.',timeout=12)
                msg='模型已回复，连接正常。'
            except SettingsError as e:msg=str(e)
            except Exception:msg='测试失败，请检查配置。'
            try:self.tested.emit(msg)
            except RuntimeError:pass
        threading.Thread(target=job,daemon=True).start()

    def finished_test(self,msg):
        self.busy(False)
        self.tip.setText(msg)

    def done(self,result):
        self.key.clear()
        super().done(result)
