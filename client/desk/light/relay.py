"""Windows workstation profile. Never reuse a bearer token across base URLs."""
from dataclasses import asdict, dataclass
import getpass
import json
from pathlib import Path
import sys
import warnings

import httpx

from openai_responses_client import ModelError

PROFILE = Path(__file__).with_suffix('.json')


@dataclass(frozen=True)
class Relay:
    base_url: str
    model: str

    @classmethod
    def parse(cls, base_url, model):
        if not isinstance(base_url, str) or not isinstance(model, str):
            raise ValueError('地址和模型名必须是字符串。')
        try:
            url = httpx.URL(base_url.strip().rstrip('/'))
        except httpx.InvalidURL:
            raise ValueError('无效的中转地址。') from None
        if (url.scheme != 'https' or not url.host or url.userinfo or url.query or url.fragment
                or url.path.endswith('/responses')):
            raise ValueError('请填写 HTTPS Base URL，不含密钥、查询参数或 /responses。')
        model = model.strip()
        if not model or not model.isprintable() or len(model) > 150:
            raise ValueError('无效的模型名。')
        return cls(str(url).rstrip('/'), model)

    @classmethod
    def load(cls):
        config = json.loads(PROFILE.read_text(encoding='utf-8-sig'))
        if not isinstance(config, dict) or set(config) != {'base_url', 'model'}:
            raise ValueError('relay.json 只接受 base_url 和 model，不要把密钥放入文件。')
        return cls.parse(**config)

    @property
    def target(self):
        return 'Tongyuan-RUA/G1/' + self.base_url

    def key(self):
        import win32cred, pywintypes
        try:
            blob = win32cred.CredRead(self.target, win32cred.CRED_TYPE_GENERIC)['CredentialBlob']
        except pywintypes.error as exc:
            raise ModelError('该地址无可用的 Windows 凭据，请输入“配置”。') from exc
        return blob.decode('utf-16-le')

    def configure(self):
        import win32cred
        if not sys.stdin.isatty():
            raise ValueError('只允许在本机交互终端修改凭据。')
        base = input(f'API Base URL [{self.base_url}]：').strip() or self.base_url
        model = input(f'模型 [{self.model}]：').strip() or self.model
        profile = self.parse(base, model)
        with warnings.catch_warnings():
            warnings.simplefilter('error', getpass.GetPassWarning)
            key = getpass.getpass('API Key（不回显；回车保留此地址已有凭据）：')
        if key:
            if not key.isascii() or any(c.isspace() for c in key):
                raise ValueError('密钥格式无效。')
            win32cred.CredWrite(dict(Type=win32cred.CRED_TYPE_GENERIC, TargetName=profile.target,
                                     UserName='RUA-G1', CredentialBlob=key,
                                     Persist=win32cred.CRED_PERSIST_LOCAL_MACHINE), 0)
        else:
            profile.key()
        PROFILE.write_text(json.dumps(asdict(profile), indent=2)+'\n', encoding='utf-8')
        return profile
