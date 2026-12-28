"""Check bundled model references without connecting to any device."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ASSETS = Path(__file__).resolve().parents[1] / "assets"


class PortableAssets(unittest.TestCase):
    def test_scene_files(self):
        scenes = list((ASSETS / "office/scene").glob("*.xml"))
        self.assertIn(ASSETS / "office/scene/g1_table.xml", scenes)
        for scene in scenes:
            for elem in ET.parse(scene).iter():
                if elem.get("file"):
                    self.check_file(scene.parent, elem.get("file"))

    def test_g1_meshes(self):
        urdf = ASSETS / "walk/g1_29dof_rev_1_0.urdf"
        for elem in ET.parse(urdf).iter("mesh"):
            self.check_file(urdf.parent, elem.attrib["filename"])

    def check_file(self, base, name):
        target = (base / name).resolve()
        self.assertFalse(Path(name).is_absolute(), name)
        self.assertIn(ASSETS, target.parents)
        self.assertTrue(target.is_file(), target)
