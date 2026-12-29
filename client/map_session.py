"""Manage the optional local WSL mapper and the read-only SSH subscription."""
import json
import os
from pathlib import Path
import subprocess
import threading
import time

from PyQt5.QtCore import QObject, pyqtSignal

from client.map_ssh import stream_arguments, wsl_arguments


class Session(QObject):
    update = pyqtSignal(object)
    finished = pyqtSignal(object)

    def __init__(self, parent):
        super().__init__(parent)
        self.stop = threading.Event()
        self.last = time.monotonic()
        self.interrupted = False
        self.color_enabled=False
        self.recorder=None
        self.color_error=""

    def start(self):
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        source = mapper = None
        done = {}
        try:
            ssh = Path(os.environ["SystemRoot"])/"System32/OpenSSH/ssh.exe"
            flags = subprocess.CREATE_NO_WINDOW
            mapper = subprocess.Popen(["wsl.exe", *wsl_arguments()], stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      creationflags=flags)

            def watch():
                while not self.stop.wait(.2):
                    if time.monotonic()-self.last > (18 if source else 40):
                        self.interrupted = True
                        self.stop.set()
                if source is not None:
                    source.stdin.close()
                    try:
                        source.wait(6)
                    except subprocess.TimeoutExpired:
                        source.kill()
                elif not mapper.stdin.closed:
                    mapper.stdin.close()
                try:
                    mapper.wait(145)
                except subprocess.TimeoutExpired:
                    mapper.kill()

            threading.Thread(target=watch,daemon=True).start()
            for line in mapper.stdout:
                if line.startswith(b"MAP "):
                    data=json.loads(line[4:])
                    self.last=time.monotonic()
                    if self.color_enabled and "ready" in data:
                        try:
                            from client.map_continuous import Recorder
                            from client.map_data import default_root
                            self.recorder=Recorder(default_root()/data["ready"])
                        except Exception as exc:
                            self.color_error=str(exc)[:100]
                    if self.recorder and data.get("scan_start"):
                        self.recorder.submit("pose",(data["scan_start"],data["pose"]))
                    if "ready" in data and not self.stop.is_set() and source is None:
                        source = subprocess.Popen([str(ssh), *stream_arguments()], stdin=subprocess.PIPE,
                                                  stdout=mapper.stdin, stderr=subprocess.DEVNULL,
                                                  creationflags=flags)
                        mapper.stdin.close()
                    if "done" in data:
                        done=data
                    else:
                        self.update.emit(data)
            if mapper.wait(6) or not self.stop.is_set() or source is None or source.wait(3)!=0:
                self.interrupted=True
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired):
            self.interrupted=True
        finally:
            self.stop.set()
            if source and not source.stdin.closed:
                source.stdin.close()
            try:
                if self.recorder:
                    try:
                        self.recorder.close()
                        done["color_count"]=self.recorder.count
                        self.color_error=self.recorder.error
                    except Exception as exc:
                        self.color_error=str(exc)[:100]
                if self.color_enabled:
                    done["color_error"]=self.color_error
                self.finished.emit(done)
            except RuntimeError:
                pass
