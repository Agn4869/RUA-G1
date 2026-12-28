"""RUA G1 Desktop shortcut target."""

from pathlib import Path
import os, sys, runpy, traceback, ctypes

root = Path(__file__).resolve().parent
client = root / "client"
os.chdir(client)
sys.path.insert(0, str(client))
sys.dont_write_bytecode = True
try:
    runpy.run_path(str(client / "main.pyw"), run_name="__main__")
except Exception:
    log = root / "audit" / "startup.log"
    log.parent.mkdir(exist_ok=True)
    log.write_text(traceback.format_exc(), encoding="utf8")
    ctypes.windll.user32.MessageBoxW(0, "启动失败，请查看 " + str(log), "RUA G1 工作台", 16)
