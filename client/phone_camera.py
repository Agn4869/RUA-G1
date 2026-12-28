"""Desktop-only HTTPS camera receiver. No frame history or read endpoint."""
import io
import ipaddress
import secrets
import ssl
import tempfile
import threading
import time
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image

PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RUA · 第三视角</title>
<style>
*{box-sizing:border-box}
body{background:#101827;color:white;font:16px system-ui;text-align:center;margin:0;padding:14px;
display:grid;align-items:center;gap:12px;min-height:100dvh}
canvas{width:100%;max-height:58dvh;object-fit:contain;border-radius:14px;background:#060c16}
button{padding:12px 14px;border:0;background:#2b3951;color:white;border-radius:12px;font:inherit}
#share{background:#1972e6;width:100%;margin-top:12px}
#state,small{color:#abbed6;font-size:13px}h3{margin:0}
#tools{display:flex;gap:6px;justify-content:center}
@media(orientation:landscape){body{grid-template-columns:minmax(0,1fr) 280px}
canvas{max-height:90dvh}button{padding:10px}h3{font-size:16px}}
</style>
<video hidden muted autoplay playsinline></video><canvas></canvas>
<section><h3>RUA G1 · 第三视角</h3>
<p id="state">请允许使用后置摄像头</p>
<div id="tools"><button id="left">↶ 左转</button><button id="reset">原方向</button><button id="right">右转 ↷</button></div>
<button id="share">开启相机</button>
<p><small>预览即上传方向，请保持网页在前台。真机任务会录像，在线画面将随观察图发送给配置的模型。</small></p></section>
<script>
const video=document.querySelector('video'), btn=document.querySelector('#share'),
msg=document.querySelector('#state'), canvas=document.querySelector('canvas');
let angle=0;
function draw(){
  const w=video.videoWidth,h=video.videoHeight;
  if(!w||!h||video.readyState<2)return false;
  const k=Math.min(1,960/Math.max(w,h)),dw=Math.round(w*k),dh=Math.round(h*k);
  canvas.width=angle%180?dh:dw;canvas.height=angle%180?dw:dh;
  const ctx=canvas.getContext('2d');
  ctx.translate(canvas.width/2,canvas.height/2);
  ctx.rotate(angle*Math.PI/180);
  ctx.drawImage(video,-dw/2,-dh/2,dw,dh);
  return true;
}
function rotate(delta){angle=(angle+delta+360)%360;draw()}
document.querySelector('#left').onclick=()=>rotate(-90);
document.querySelector('#right').onclick=()=>rotate(90);
document.querySelector('#reset').onclick=()=>rotate(-angle);
let generation=0;
function stop(reason){
  generation++;
  if(video.srcObject) video.srcObject.getTracks().forEach(t=>t.stop());
  video.srcObject=null; canvas.width=canvas.width; btn.textContent='重新开启'; msg.textContent=reason;
}
async function start(){
  const id=++generation; btn.disabled=true;
  try{
    const stream=await navigator.mediaDevices.getUserMedia({audio:false,
      video:{facingMode:{ideal:'environment'},width:{ideal:960},height:{ideal:540}}});
    if(id!==generation){stream.getTracks().forEach(t=>t.stop());return}
    video.srcObject=stream; await video.play(); btn.textContent='停止共享';
    while(id===generation){
      btn.disabled=false;
      const now=performance.now();
      if(!draw()){await new Promise(resolve=>setTimeout(resolve,100));continue}
      const jpg=await new Promise(resolve=>canvas.toBlob(resolve,'image/jpeg',.78));
      if(id!==generation)return;
      const ctrl=new AbortController(), timeout=setTimeout(()=>ctrl.abort(),4000);
      const r=await fetch(location.pathname,{method:'POST',body:jpg,signal:ctrl.signal,cache:'no-store'});
      clearTimeout(timeout);
      if(!r.ok)throw Error('HTTP '+r.status);
      if(id===generation)msg.textContent='正在共享 · '+new Date().toLocaleTimeString();
      await new Promise(resolve=>setTimeout(resolve,Math.max(0,250-performance.now()+now)));
    }
  }catch(e){if(id===generation)stop('相机或连接不可用 · '+e.message)}
  finally{btn.disabled=false}
}
btn.onclick=()=>video.srcObject?stop('共享已停止'):start();
window.onpagehide=()=>stop('共享已停止');start();
</script></html>""".encode()


def tls_context(host):
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    key = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([x509.NameAttribute(x509.NameOID.COMMON_NAME, "RUA phone camera")])
    now = datetime.now(timezone.utc)
    cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name)
            .public_key(key.public_key()).serial_number(x509.random_serial_number())
            .not_valid_before(now-timedelta(minutes=5)).not_valid_after(now+timedelta(days=7))
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address(host))]), False)
            .sign(key, hashes.SHA256()))
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    with tempfile.TemporaryDirectory() as tmp:
        pem = Path(tmp)/"session.pem"
        pem.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                          serialization.NoEncryption())+cert.public_bytes(serialization.Encoding.PEM))
        ctx.load_cert_chain(str(pem))
    return ctx


class Receiver(ThreadingHTTPServer):
    allow_reuse_address = False
    def __init__(self, host, port, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.frame = None
        self.closed = False
        self.slots = threading.BoundedSemaphore(6)
        self.route = "/"+secrets.token_hex(8)
        self.ctx = tls_context(host)
        super().__init__((host, port), Upload)
        self.url = f"https://{host}:{self.server_port}{self.route}"

    def process_request(self, sock, addr):
        if not self.slots.acquire(False):
            self.shutdown_request(sock)
            return
        super().process_request(sock, addr)

    def process_request_thread(self, sock, addr):
        try:
            sock.settimeout(3)
            with self.ctx.wrap_socket(sock, server_side=True) as secure:
                self.finish_request(secure, addr)
        except OSError:
            pass
        finally:
            sock.close()
            self.slots.release()

    def start(self):
        threading.Thread(target=self.serve_forever, args=(.08,), daemon=True).start()
        return self

    def stop(self):
        with self.lock:
            self.closed = True
            self.frame = None
        self.shutdown()
        self.server_close()

    def latest(self):
        with self.lock:
            if self.frame and self.clock()-self.frame[0] < 2:
                return self.frame[1]
            self.frame = None
            return None


class Upload(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, status, data=b""):
        self.send_response(status)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        if data:
            self.wfile.write(data)

    def do_GET(self):
        if self.path != self.server.route:
            return self.reply(404)
        self.reply(200, PAGE)

    def do_POST(self):
        s = self.server
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024*1024:
                return self.reply(413)
            raw = self.rfile.read(size)
            if self.path != s.route:
                return self.reply(403)
            if self.headers.get_content_type() != "image/jpeg":
                return self.reply(415)
            if len(raw) != size or not raw.endswith(b"\xff\xd9"):
                return self.reply(400)
            with Image.open(io.BytesIO(raw), formats=["JPEG"]) as im:
                if max(im.size)>1920 or min(im.size)<16:
                    return self.reply(413)
                im.load()
        except (ValueError, OSError, Image.DecompressionBombError, SyntaxError):
            return self.reply(400)
        with s.lock:
            if not s.closed:
                s.frame = (s.clock(), raw)
        self.reply(204)

