"""Standalone local viewer for a G1 recording. No workbench or robot startup."""
from pathlib import Path
import sys

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication, QMessageBox

from client.map_data import load
from client.map_page import MapPage


def main(path):
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app=QApplication([sys.argv[0]])
    try:
        recording=load(Path(path))
    except Exception as exc:
        QMessageBox.warning(None,"离线回放","无法打开记录\n"+str(exc))
        return 1
    page=MapPage(None)
    page.source.hide()
    page.setWindowTitle("RUA G1  ·  离线地图回放（可调密度）")
    page.resize(1320,800)
    page.finish(recording,None)
    if "rebuilt" in Path(path).parts:
        page.setWindowTitle("RUA G1  ·  修复后地图回放")
    page.show()
    if not len(recording.location):
        page.jump_motion()
    return app.exec_()


if __name__=="__main__":
    sys.exit(main(sys.argv[1]))
