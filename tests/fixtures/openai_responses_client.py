"""Responses only. No SDK retries, server-side conversation, tools or robot handle."""
import json
import os
import queue
import threading
import time

import httpx
from tongyuan_rua.core import audit
from tongyuan_rua.providers.base import DECISION_SCHEMA, decode, parse_decision

MODEL = 'gpt-6.3-astra'
FORMAT = dict(type='json_schema', name='bare_decision', strict=True, schema=DECISION_SCHEMA)


class ModelError(RuntimeError):
    pass


def decision(response):
    if response.get('status') != 'completed' or response.get('error') or response.get('incomplete_details'):
        raise ModelError('NOT_COMPLETED')
    parts = response['output']
    if any(x.get('type') not in ('message', 'reasoning') for x in parts):
        raise ModelError('UNEXPECTED_OUTPUT')
    messages = [x for x in parts if x['type'] == 'message']
    if len(messages) != 1:
        raise ModelError('EXPECTED_ONE_MESSAGE')
    msg = messages[0]
    if (msg.get('role') != 'assistant' or msg.get('status') != 'completed' or
            len(msg['content']) != 1 or msg['content'][0]['type'] != 'output_text'):
        raise ModelError('INVALID_OR_REFUSED')
    text = msg['content'][0]['text']
    if list(decode(text)) != ['code','done']:  # no fences, duplicate keys or partial JSON
        raise ModelError('DECISION_ORDER')
    return parse_decision(text)


class Responses:
    def __init__(self, *, effort='high', smoke_url=None, placeholder=None, relay=None):
        if effort not in ('medium','high','xhigh'):
            raise ModelError('INVALID_EFFORT')
        self.effort = effort
        self.local = smoke_url is not None
        self.model = MODEL
        if self.local:
            base, self.key = smoke_url, placeholder
        elif relay is not None:
            base, self.key, self.model = relay.base_url, relay.key(), relay.model
        else:
            base = os.getenv('OPENAI_BASE_URL', 'https://api.openai.com/v1')
            self.key = os.getenv('OPENAI_API_KEY')
        if not self.key or not self.key.isascii() or any(c.isspace() for c in self.key):
            raise ModelError('MISSING_OR_INVALID_OPENAI_API_KEY')
        url = httpx.URL(base)
        local = url.host in ('127.0.0.1', '::1', 'localhost')
        if (not url.host or url.userinfo or url.query or url.fragment or (self.local and not local)
                or not (url.scheme == 'https' or local and url.scheme == 'http')):
            raise ModelError('USE_TRUSTED_HTTPS_OR_LOOPBACK_BASE')
        self.endpoint = str(url).rstrip('/') + '/responses'
        self.proxy = None if local else (os.getenv('OPENAI_HTTP_PROXY') or os.getenv('HTTPS_PROXY'))
        self.history = []

    def commit(self, answer, feedback):
        # Bound history size. The worker itself survives all turns, including a request retry.
        self.history.append({'code': answer['code'], 'feedback': feedback})
        self.history = self.history[-4:]

    def payload(self, prompt, items):
        content = []
        if self.history:
            content.append(dict(type='input_text', text=json.dumps({'recent_cells': self.history}, ensure_ascii=False)))
        for x in items:
            if x['type'] == 'image':
                content.append(dict(type='input_image', image_url=x['url'], detail='high'))
            else:
                content.append(dict(type='input_text', text=x['text']))
        obj = dict(model=self.model, reasoning={'effort': self.effort}, service_tier='default', tools=[],
                   text={'format': FORMAT}, store=False, stream=False, instructions=prompt,
                   input=[dict(role='user', content=content)])
        return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()

    def _post(self, body, timeout):
        # Only this function runs on the network thread. It cannot execute code or retry.
        received = bytearray()
        status = None
        try:
            with httpx.Client(proxy=self.proxy, trust_env=False, follow_redirects=False,
                              timeout=httpx.Timeout(timeout, connect=min(10., timeout))) as http:
                headers = {'Authorization': 'Bearer ' + self.key, 'Content-Type': 'application/json',
                           'Accept-Encoding': 'identity'}
                with http.stream('POST', self.endpoint, headers=headers, content=body) as r:
                    status = r.status_code
                    for block in r.iter_bytes():
                        received.extend(block)
                        if len(received) > 4_000_000:
                            raise ModelError('OVERSIZED_RESPONSE')
        except (httpx.TimeoutException, httpx.NetworkError, httpx.RemoteProtocolError) as exc:
            if received or (status is not None and status != 200):
                raise ModelError('PARTIAL_RESPONSE_NO_RETRY') from None
            return None, type(exc).__name__
        if status != 200:
            if status in (429, 502, 503, 504):
                # Retry only an empty denial or an explicit error envelope with no output.
                if not received or set(decode(received)) == {'error'}:
                    return None, 'HTTP_' + str(status)
            raise ModelError('HTTP_' + str(status))
        if self.key.encode() in received:
            raise ModelError('UNSAFE_RESPONSE')
        return decode(received), None

    def decide(self, prompt, items, turn, deadline, check_unsent):
        body = self.payload(prompt, items)
        fingerprint = audit.digest(body)
        for i in range(4):
            check_unsent()
            start = time.monotonic()
            remaining = deadline - start
            if remaining <= 0:
                raise ModelError('TURN_TIMEOUT')
            event = dict(attempt=i + 1, request_sha256=fingerprint, bytes=len(body))
            audit.append(turn/'attempts.jsonl', dict(**event, stage='sending'))
            result = queue.Queue(1)

            def send():
                try:
                    result.put(self._post(body, min(.35 if self.local and i == 1 else 240., remaining)))
                except Exception as exc:
                    result.put(exc)

            threading.Thread(target=send, name='responses-once', daemon=True).start()
            try:
                while True:
                    check_unsent()
                    if time.monotonic() >= deadline:
                        raise ModelError('TURN_TIMEOUT')
                    try:
                        answer = result.get(timeout=.05)
                        break
                    except queue.Empty:
                        pass
                check_unsent()
                if time.monotonic() >= deadline:
                    raise ModelError('TURN_TIMEOUT')
                if isinstance(answer, Exception):
                    raise answer
                response, reason = answer
                if reason is None:
                    parsed = decision(response)
                    usage = response.get('usage') or {}
                    tokens = {k: v for k, v in usage.items() if type(v) is int and k in
                              ('input_tokens', 'output_tokens', 'total_tokens')}
                    event.update(stage='accepted', usage=tokens or None)
                    return parsed
                if i == 3:
                    raise ModelError('RETRY_EXHAUSTED')
                wait = (.1 if self.local else 1.) * 2**i
                event.update(stage='retry', reason=reason, wait_s=wait, usage=None)
            except BaseException as exc:
                event.update(stage='stopped', reason=str(exc) if isinstance(exc, ModelError) else type(exc).__name__, usage=None)
                raise
            finally:
                audit.append(turn/'attempts.jsonl', dict(**event, elapsed_s=time.monotonic()-start))
            until = time.monotonic() + wait
            if until >= deadline:
                raise ModelError('TURN_TIMEOUT')
            while time.monotonic() < until:
                check_unsent()
                time.sleep(max(0, min(.05, until-time.monotonic())))
