"""One persistent state process per SSH session; no listening ports or startup service."""
from contextlib import contextmanager
import hashlib
import io
from pathlib import Path
import subprocess
import tarfile
import time

from tongyuan_rua.core.sandbox import bounded

ROOT = Path(__file__).resolve().parent.parent
SSH = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ForwardAgent=no',
       '-o', 'ClearAllForwardings=yes', '-o', 'ConnectTimeout=7', '-o', 'ServerAliveInterval=10',
       '-o', 'ServerAliveCountMax=2', 'G1']
FILES = ('state.cpp', 'camera.cpp', 'build.sh')


def bundle():
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w', format=tarfile.USTAR_FORMAT) as tar:
        for name in FILES:
            data = (ROOT/'orin'/name).read_bytes().replace(b'\r\n', b'\n')
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(data), 0o600
            tar.addfile(info, io.BytesIO(data))
    return buf.getvalue()


PAYLOAD = bundle()
DIGEST = hashlib.sha256(PAYLOAD).hexdigest()
REMOTE = 'rua-light-' + DIGEST[:16]


def preflight():
    # No device opens, writes, ownership changes or vendor service calls.
    script = (ROOT/'orin/build.sh').read_bytes().replace(b'\r\n', b'\n')
    return subprocess.run([*SSH, 'bash -s -- check'], input=script, timeout=20).returncode == 0


def deploy():
    if not preflight():
        print('预检未通过，没有部署。')
        return
    print('只在 Orin 新建 ~/'+REMOTE+'，不覆盖已有目录，不启动服务。')
    if input('确认仅安装只读程序请输入 INSTALL：') != 'INSTALL':
        return
    command = f'''set -eu
umask 077
cd "$HOME"
test ! -e {REMOTE} && test ! -L {REMOTE} || {{ echo 'Destination exists; nothing overwritten.'; exit 2; }}
stage=$(mktemp -d "$HOME/.rua-build.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
cd "$stage"
cat > bundle.tar
echo '{DIGEST}  bundle.tar' | sha256sum -c -
tar -xf bundle.tar
bash build.sh build
cd "$HOME"
mv -nT "$stage" {REMOTE}
test ! -e "$stage"
trap - EXIT'''
    result = subprocess.run([*SSH, command], input=PAYLOAD, timeout=120)
    print('独立安装完成，尚未连接。' if not result.returncode else '未安装新版本，原有目录不变。')


@contextmanager
def observe():
    command = f'ulimit -c 0; cd "$HOME/{REMOTE}" && exec ./state'
    with subprocess.Popen([*SSH, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        try:
            if bounded(time.monotonic()+15, lambda: proc.stdout.readline(256), 'SSH') != b'READY\n':
                raise ConnectionError('G1 状态服务未就绪。请先检查只读版本是否已部署。')
            yield proc
        finally:
            proc.stdin.close()
            try:
                proc.wait(3)
            except subprocess.TimeoutExpired:
                proc.kill()


def snapshot(kind):
    if kind not in ('depth','rgbd'):
        raise ValueError('未知相机请求')
    cmd = f'ulimit -c 0; cd "$HOME/{REMOTE}" && test -x ./camera && exec timeout -k 2 14 ./camera {kind}'
    out = subprocess.run([*SSH, cmd], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, timeout=24)
    if out.returncode:
        raise OSError('相机程序不可用或本帧失败')
    return io.BytesIO(out.stdout)
