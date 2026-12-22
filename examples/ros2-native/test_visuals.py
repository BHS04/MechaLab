import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from visuals import load_visual_scene


class VisualsTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.doc_path = self.root / "visuals.json"
        self.file = self.root / ("mesh_" + "a" * 32 + ".obj")
        self.mesh = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"
        self.file.write_bytes(self.mesh)
        self.doc = {
            "schema": "mechalab.native-visuals.v1",
            "manifest_sha256": "f" * 64,
            "meshes": [{
                "body_id": "abcdabcd-abcd-abcd-abcd-abcdabcdabcd",
                "frame": "mechalab_body_abcdabcdabcdabcdabcdabcdabcdabcd",
                "name": "chassis",
                "file": self.file.name,
                "sha256": hashlib.sha256(self.mesh).hexdigest(),
                "rgba": [.2, .6, .8, 1.],
            }],
        }

    def write(self):
        self.doc_path.write_text(json.dumps(self.doc))

    def test_preserves_local_mesh_and_saved_revision(self):
        self.write()
        revision, meshes = load_visual_scene(self.root)
        self.assertEqual(self.doc["manifest_sha256"], revision)
        self.assertEqual(self.file.resolve().as_uri(), meshes[0]["uri"])

    def test_rejects_wrong_digest_and_escape(self):
        self.write()
        self.file.write_bytes(b"modified")
        with self.assertRaisesRegex(ValueError, "digest"):
            load_visual_scene(self.root)
        self.doc["meshes"][0]["file"] = "../mesh_" + "a" * 32 + ".obj"
        self.write()
        with self.assertRaises(ValueError):
            load_visual_scene(self.root)

    def test_refuses_symlinks_even_when_hash_matches(self):
        self.write()
        other = self.root / "alternate.obj"
        self.file.rename(other)
        self.file.symlink_to(other)
        with self.assertRaisesRegex(ValueError, "regular file"):
            load_visual_scene(self.root)
