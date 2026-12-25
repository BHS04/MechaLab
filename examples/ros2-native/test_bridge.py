import copy
import hashlib
import io
import json
import os
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch

from bridge import PERIOD_NS, SAMPLES, SCHEMA, check_environment, load_urdf_binding, records, telemetry


def stream(header=None, mutate=lambda item: item):
    header = header or {
        "type": "header", "schema": SCHEMA, "engine": "rapier3d-f64",
        "step_ns": 4_166_667, "sample_period_ns": PERIOD_NS, "sample_count": SAMPLES,
        "joints": [{"name": "hinge", "unit": "rad"}, {"name": "slider", "unit": "m"}],
    }
    items = [header]
    for i in range(1, SAMPLES + 1):
        items.append(mutate({"type": "sample", "tick": 12 * i, "sim_time_ns": PERIOD_NS * i,
                             "position": [0.5, 0.1], "active_contact_pairs": 1}))
    return io.BytesIO(b"".join((json.dumps(item) + "\n").encode() for item in items))


class BridgeTest(unittest.TestCase):
    def test_maps_positions_and_simulation_time(self):
        result = list(records(stream()))
        self.assertEqual(len(result), SAMPLES)
        self.assertEqual(result[0], (["hinge", "slider"], PERIOD_NS, [0.5, 0.1]))
        self.assertEqual(result[-1][1], 5_000_000_000)

    def test_refuses_non_finite_and_out_of_order_samples(self):
        for bad in [{"position": [float("nan"), .1]}, {"tick": 24}, {"sim_time_ns": 0},
                    {"position": [True, .1]}, {"position": [.1]}]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                list(records(stream(mutate=lambda frame: dict(frame, **bad))))

    def test_refuses_truncation_and_extra_data(self):
        data = stream().getvalue()
        for change in (data[:-2], data + b"unexpected\n", b"x" * 40_000 + b"\n"):
            with self.subTest(size=len(change)), self.assertRaises(ValueError):
                list(records(io.BytesIO(change)))

    def test_refuses_duplicate_names(self):
        source = stream()
        header = json.loads(source.readline())
        header["joints"].append(copy.deepcopy(header["joints"][0]))
        with self.assertRaisesRegex(ValueError, "duplicated"):
            list(records(stream(header=header)))

    def test_validates_body_poses_and_stable_frame_ids(self):
        header = json.loads(stream().readline())
        header["body_frames"] = [{
            "frame": "mechalab_body_abcdabcdabcdabcdabcdabcdabcdabcd",
            "body_id": "abcdabcd-abcd-abcd-abcd-abcdabcdabcd",
            "name": "Saved chassis",
        }]
        pose = {"translation_m": [0., 0., 0.5], "rotation_xyzw": [0., 0., 0., 1.]}
        source = stream(header, lambda item: dict(item, body_poses=[pose]))
        data = list(telemetry(source, require_body_poses=True))
        self.assertEqual(data[-1][-2], header["body_frames"])
        self.assertEqual(data[-1][-1], [([0., 0., .5], [0., 0., 0., 1.])])
        for bad in ([], [dict(pose, rotation_xyzw=[0., 0., 0., 0.])],
                    [dict(pose, translation_m=[float("inf"), 0., 0.])]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                list(telemetry(stream(header, lambda item: dict(item, body_poses=bad))))
        header["body_frames"][0]["frame"] = "mechalab_world"
        with self.assertRaisesRegex(ValueError, "match its saved ID"):
            list(telemetry(stream(header, lambda item: dict(item, body_poses=[pose]))))
        with self.assertRaisesRegex(ValueError, "no valid body frame"):
            list(telemetry(stream(), require_body_poses=True))

    def test_urdf_binding_requires_revision_identity_and_matching_units(self):
        sha = "a" * 64
        hinge, slide = "joint_" + "1" * 32, "joint_" + "2" * 32
        xml = (f"<!-- mechalab_manifest_sha256: {sha} -->"
               f'<robot name="test"><joint name="{slide}" type="prismatic"/>'
               f'<joint name="{hinge}" type="continuous"/>'
               '<joint name="fixed_offset" type="fixed"/></robot>')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(xml)
            binding = load_urdf_binding(path)
            self.assertEqual(binding, (sha, {hinge: "rad", slide: "m"}, None, None))
            for malformed in (xml.replace(sha, "bad"), xml.replace(slide, hinge),
                              xml.replace("prismatic", "floating"), "<broken",
                              '<!DOCTYPE robot []>' + xml):
                path.write_text(malformed)
                with self.subTest(malformed=malformed), self.assertRaises(ValueError):
                    load_urdf_binding(path)
        header = json.loads(stream().readline())
        header.update(joint_identity="urdf_uuid_v1", manifest_sha256=sha,
                      joints=[{"name": hinge, "unit": "rad"}, {"name": slide, "unit": "m"}])
        samples = list(telemetry(stream(header), urdf_binding=binding))
        self.assertEqual(samples[0][:3], ([hinge, slide], PERIOD_NS, [0.5, 0.1]))
        for change in ({"manifest_sha256": "b" * 64}, {"joint_identity": None},
                       {"joints": [{"name": hinge, "unit": "m"}, {"name": slide, "unit": "rad"}]},
                       {"joints": [{"name": "joint_" + "3" * 32, "unit": "rad"},
                                   {"name": slide, "unit": "m"}]}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(telemetry(stream(dict(header, **change)), urdf_binding=binding))
        with self.assertRaises(ValueError):
            list(telemetry(stream(header)))

    def test_physics_urdf_requires_matching_settings_and_masses(self):
        revision = "a" * 64
        name = "joint_" + "1" * 32
        other = "joint_" + "2" * 32
        body_id = "12345678-1234-1234-1234-123456789abc"
        settings = {"version": 1, "source_sha256": revision, "floor": False,
                    "friction": .4, "bodies": [{"body_id": body_id, "mass_kg": .125}]}
        def binding_fields(settings):
            encoded = json.dumps(settings, separators=(",", ":"))
            return {"physics_settings_json": encoded,
                    "physics_settings_sha256": hashlib.sha256(encoded.encode()).hexdigest()}
        fields = binding_fields(settings)
        xml = (f"<!-- mechalab_manifest_sha256: {revision} -->"
               f"<!-- mechalab_physics_settings_sha256: {fields['physics_settings_sha256']} -->"
               f'<robot name="test"><joint name="{name}" type="continuous"/>'
               f'<joint name="{other}" type="prismatic"/>'
               f'<link name="body_{body_id.replace("-", "")}"><collision/>'
               '<inertial><mass value=".125"/></inertial></link></robot>')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(xml)
            binding = load_urdf_binding(path)
            path.write_text(xml.replace('value=".125"', 'value=".250"'))
            wrong_mass_binding = load_urdf_binding(path)
            path.write_text(xml.replace(f"<!-- mechalab_physics_settings_sha256: {fields['physics_settings_sha256']} -->", ""))
            with self.assertRaisesRegex(ValueError, "re-export"):
                load_urdf_binding(path)
        header = json.loads(stream().readline())
        header.update(joint_identity="urdf_uuid_v1", manifest_sha256=revision,
                      joints=[{"name": name, "unit": "rad"}, {"name": other, "unit": "m"}])
        self.assertEqual(len(list(telemetry(stream(dict(header, **fields)), urdf_binding=binding))), SAMPLES)
        for change in ({}, binding_fields(dict(settings, floor=True)),
                       binding_fields(dict(settings, friction=.6)),
                       binding_fields(dict(settings, bodies=[{"body_id": body_id, "mass_kg": .25}])),
                       dict(fields, physics_settings_sha256="b" * 64),
                       binding_fields(dict(settings, bodies=[{"body_id": body_id, "mass_kg": True}]))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                next(telemetry(stream(dict(header, **change)), urdf_binding=binding))
        with self.assertRaisesRegex(ValueError, "same saved simulation settings"):
            next(telemetry(stream(dict(header, **fields)), urdf_binding=wrong_mass_binding))

    def test_refuses_default_or_remote_domain(self):
        valid = {"ROS_DOMAIN_ID": "73", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        with patch.dict(os.environ, valid, clear=True):
            check_environment()
        for bad in ({"ROS_DOMAIN_ID": "0"}, {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
                    {"ROS_STATIC_PEERS": "192.0.2.1"}, {"ROS_DISCOVERY_SERVER": "192.0.2.1"}):
            with patch.dict(os.environ, valid | bad, clear=True), self.assertRaises(ValueError):
                check_environment()


if __name__ == "__main__":
    unittest.main()
