import copy
import hashlib
import io
import json
import os
import unittest
import tempfile
import math
from pathlib import Path
from unittest.mock import patch

from bridge import PERIOD_NS, SAMPLES, SCHEMA, check_environment, load_urdf_binding, records, telemetry, validate_pose_replay, paced_replay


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


def urdf_fixture(revision, hinge, slide, settings_digest=None, mass=.125):
    ids = ["0"*32, "12345678123412341234123456789abc", "3"*32]
    root, arm, slider = ["body_" + suffix for suffix in ids]
    xml = f"<!-- mechalab_manifest_sha256: {revision} -->"
    if settings_digest:
        xml += f"<!-- mechalab_physics_settings_sha256: {settings_digest} -->"
    xml += '<robot name="test"><link name="mecha_world"/>'
    for body in (root, arm, slider):
        xml += f'<link name="{body}">'
        if settings_digest and body != root:
            xml += f'<collision/><inertial><mass value="{mass:.3f}"/></inertial>'
        xml += '</link>'
    def joint(name, kind, parent, child):
        result = (f'<joint name="{name}" type="{kind}"><parent link="{parent}"/>'
                  f'<child link="{child}"/><origin xyz="0 0 0" rpy="0 0 0"/>')
        if kind != "fixed":
            result += '<axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="2"/>'
        return result + '</joint>'
    xml += joint("root_pose", "fixed", "mecha_world", root)
    for name, kind, parent, child in ((hinge, "continuous", root, arm), (slide, "prismatic", arm, slider)):
        suffix = name[6:]
        carrier = "joint_frame_" + suffix
        xml += f'<link name="{carrier}"/>'
        xml += joint(name, kind, parent, carrier)
        xml += joint("body_offset_" + suffix, "fixed", carrier, child)
    return xml + '</robot>'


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
        xml = urdf_fixture(sha, hinge, slide)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(xml)
            binding = load_urdf_binding(path)
            self.assertEqual(binding[:4], (sha, {hinge: "rad", slide: "m"}, None, None))
            for malformed in (xml.replace(sha, "bad"), xml.replace(slide, hinge),
                              xml.replace("prismatic", "floating"), "<broken",
                              xml.replace('link="mecha_world"', 'link="missing"'),
                              xml.replace('axis xyz="0 0 1"', 'axis xyz="0 0 2"'),
                              xml.replace('velocity="2"', 'velocity="nan"'),
                              xml.replace('<origin xyz="0 0 0" rpy="0 0 0"/>', ""),
                              xml.replace('<axis xyz="0 0 1"/>', '<mimic joint="other"/><axis xyz="0 0 1"/>'),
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
                    "friction": .4, "bodies": [{"body_id": "00000000-0000-0000-0000-000000000000", "mass_kg": None},
                        {"body_id": body_id, "mass_kg": .125},
                        {"body_id": "33333333-3333-3333-3333-333333333333", "mass_kg": .125}]}
        def binding_fields(settings):
            encoded = json.dumps(settings, separators=(",", ":"))
            return {"physics_settings_json": encoded,
                    "physics_settings_sha256": hashlib.sha256(encoded.encode()).hexdigest()}
        fields = binding_fields(settings)
        xml = urdf_fixture(revision, name, other, fields["physics_settings_sha256"])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(xml)
            binding = load_urdf_binding(path)
            path.write_text(xml.replace('value="0.125"', 'value="0.250"'))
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

    def test_articulated_engine_requires_bound_box_settings_and_contact_free_poses(self):
        revision = "a" * 64
        hinge, slide = "joint_" + "1"*32, "joint_" + "2"*32
        ids = ["00000000-0000-0000-0000-000000000000",
               "12345678-1234-1234-1234-123456789abc",
               "33333333-3333-3333-3333-333333333333"]
        settings = {"version": 1, "source_sha256": revision, "floor": False, "friction": .4,
                    "bodies": [{"body_id": key, "mass_kg": mass} for key,mass in zip(ids,[None,.125,.125])]}
        encoded = json.dumps(settings, separators=(",",":"))
        digest = hashlib.sha256(encoded.encode()).hexdigest()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(urdf_fixture(revision, hinge, slide, digest))
            binding = load_urdf_binding(path)
        header = json.loads(stream().readline())
        frames = [{"body_id": key, "frame": "mechalab_body_" + key.replace("-",""), "name": key} for key in ids]
        header.update(engine="rapier3d-f64-articulated-passive-v1", joint_identity="urdf_uuid_v1",
                      manifest_sha256=revision, physics_settings_json=encoded, physics_settings_sha256=digest,
                      body_frames=frames, joints=[{"name": hinge,"unit":"rad"},{"name":slide,"unit":"m"}])
        pose = {"translation_m":[0.,0.,0.],"rotation_xyzw":[0.,0.,0.,1.]}
        mutate = lambda row: dict(row,active_contact_pairs=0,body_poses=[pose]*3)
        self.assertEqual(len(list(telemetry(stream(header, mutate), urdf_binding=binding))), SAMPLES)
        with self.assertRaisesRegex(ValueError, "matching box"):
            list(telemetry(stream(header, mutate)))
        with self.assertRaisesRegex(ValueError, "invalid simulation sample"):
            list(telemetry(stream(header, lambda row: dict(mutate(row),active_contact_pairs=1)), urdf_binding=binding))
        with self.assertRaisesRegex(ValueError, "no valid body frame"):
            list(telemetry(stream(dict(header,body_frames=[]), mutate), urdf_binding=binding))
        motor_header = dict(header, engine="rapier3d-f64-articulated-motors-v1",
                            motor_effort_measurement="unavailable")
        command = {"target":.1,"stiffness":10.,"damping":.1,"max_effort":.08}
        motor_sample = lambda row: dict(mutate(row),motor_commands=[command,None])
        self.assertEqual(len(list(telemetry(stream(motor_header,motor_sample), urdf_binding=binding))),SAMPLES)
        with self.assertRaisesRegex(ValueError, "effort measurement must be unavailable"):
            list(telemetry(stream(dict(motor_header,motor_effort_measurement="measured"),motor_sample),urdf_binding=binding))
        for bad in ([dict(command,max_effort=-1.),None], [dict(command,impulse=0.),None], [], [None,None]):
            with self.subTest(commands=bad), self.assertRaisesRegex(ValueError,"motor command"):
                list(telemetry(stream(motor_header,lambda row: dict(mutate(row),motor_commands=bad)),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError, "unexpected articulated motor commands"):
            list(telemetry(stream(header,motor_sample),urdf_binding=binding))

    def test_floor_profile_requires_exact_floor_binding_and_observations(self):
        revision = "a"*64
        hinge, slide = "joint_"+"1"*32, "joint_"+"2"*32
        ids = ["00000000-0000-0000-0000-000000000000",
               "12345678-1234-1234-1234-123456789abc",
               "33333333-3333-3333-3333-333333333333"]
        settings = {"version":1,"source_sha256":revision,"floor":True,"friction":.4,
                    "bodies":[{"body_id":key,"mass_kg":mass} for key,mass in zip(ids,[None,.125,.125])]}
        encoded = json.dumps(settings,separators=(",",":"))
        digest = hashlib.sha256(encoded.encode()).hexdigest()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"test.urdf"
            path.write_text(urdf_fixture(revision,hinge,slide,digest))
            binding = load_urdf_binding(path)
        header = json.loads(stream().readline())
        frames = [{"body_id":key,"frame":"mechalab_body_"+key.replace("-",""),"name":key} for key in ids]
        header.update(engine="rapier3d-f64-articulated-floor-v1",joint_identity="urdf_uuid_v1",
                      manifest_sha256=revision,physics_settings_json=encoded,physics_settings_sha256=digest,
                      body_frames=frames,joints=[{"name":hinge,"unit":"rad"},{"name":slide,"unit":"m"}])
        pose = {"translation_m":[0.,0.,0.],"rotation_xyzw":[0.,0.,0.,1.]}
        active = {"body_id":ids[1],"gap_m":.001,"vertical_com_velocity_m_s":0.,
                  "active_pair":True,"solver_normal_impulse_n_s":.005,"interval_normal_impulse_n_s":.06}
        inactive = dict(active,body_id=ids[2],active_pair=False,solver_normal_impulse_n_s=0.)
        def sample(row, contacts=None, count=1):
            return dict(row,active_contact_pairs=count,body_poses=[pose]*3,
                        floor_contacts=[active,inactive] if contacts is None else contacts)
        self.assertEqual(len(list(telemetry(stream(header,sample),urdf_binding=binding))),SAMPLES)
        with self.assertRaisesRegex(ValueError,"matching box"):
            list(telemetry(stream(dict(header,engine="rapier3d-f64-articulated-passive-v1"),sample),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError,"matching box"):
            list(telemetry(stream(header,sample)))
        for bad in ([active,active],[dict(active,body_id=ids[0]),inactive],
                    [dict(active,solver_normal_impulse_n_s=-.1),inactive],
                    [dict(active,interval_normal_impulse_n_s=.001),inactive],
                    [active,dict(inactive,solver_normal_impulse_n_s=.001)],
                    [dict(active,gap_m=float("nan")),inactive],[]):
            with self.subTest(contacts=bad), self.assertRaisesRegex(ValueError,"floor contact"):
                list(telemetry(stream(header,lambda row:sample(row,bad)),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError,"floor pair count"):
            list(telemetry(stream(header,lambda row:sample(row,count=0)),urdf_binding=binding))
        driven = dict(header,engine="rapier3d-f64-articulated-floor-motors-v1",
                      motor_effort_measurement="unavailable",drive_joint=slide)
        command = {"target":.4,"stiffness":100.,"damping":.01,"max_effort":1.5}
        tangent_active = dict(active,horizontal_com_velocity_m_s=[.2,0.],
                              solver_tangent_impulse_sum_n_s=.002,interval_tangent_impulse_sum_n_s=.024)
        tangent_inactive = dict(inactive,horizontal_com_velocity_m_s=[0.,0.],
                                solver_tangent_impulse_sum_n_s=0.,interval_tangent_impulse_sum_n_s=0.)
        def driven_sample(row):
            return dict(sample(row,[tangent_active,tangent_inactive]),
                        motor_commands=[None,command if row["tick"]>240 else None])
        self.assertEqual(len(list(telemetry(stream(driven,driven_sample),urdf_binding=binding))),SAMPLES)
        with self.assertRaisesRegex(ValueError,"selected articulated floor motor"):
            list(telemetry(stream(dict(driven,drive_joint=hinge),driven_sample),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError,"command schedule"):
            list(telemetry(stream(driven,lambda row:dict(driven_sample(row),motor_commands=[command,None])),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError,"floor tangent impulse"):
            list(telemetry(stream(driven,lambda row:dict(driven_sample(row),floor_contacts=[dict(tangent_active,interval_tangent_impulse_sum_n_s=.001),tangent_inactive])),urdf_binding=binding))
        with self.assertRaisesRegex(ValueError,"floor horizontal velocity"):
            list(telemetry(stream(driven,lambda row:dict(driven_sample(row),floor_contacts=[dict(tangent_active,horizontal_com_velocity_m_s=[float("nan"),0.]),tangent_inactive])),urdf_binding=binding))

    def test_preflight_rejects_flipped_axis_and_wrong_body_frames(self):
        sha = "a" * 64
        hinge, slide = "joint_" + "1"*32, "joint_" + "2"*32
        xml = urdf_fixture(sha, hinge, slide)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.urdf"
            path.write_text(xml)
            binding = load_urdf_binding(path)
            path.write_text(xml.replace('axis xyz="0 0 1"', 'axis xyz="0 0 -1"', 1))
            reversed_binding = load_urdf_binding(path)
        frames = [{"body_id": key, "frame": "mechalab_body_" + key.replace("-", ""), "name": key}
                  for key in sorted(binding.body_ids)]
        q = [0., 0., math.sin(.25), math.cos(.25)]
        positions = [[0., 0., 0.], [0., 0., 0.], [0., 0., .1]]
        rotations = [[0., 0., 0., 1.], q, q]
        poses = [{"translation_m": p, "rotation_xyzw": r} for p,r in zip(positions, rotations)]
        header = json.loads(stream().readline())
        header.update(joint_identity="urdf_uuid_v1", manifest_sha256=sha, body_frames=frames,
                      joints=[{"name": hinge, "unit": "rad"}, {"name": slide, "unit": "m"}])
        samples = list(telemetry(stream(header, lambda item: dict(item, body_poses=poses)),
                                 require_body_poses=True, urdf_binding=binding))
        p, a = validate_pose_replay(samples, binding, (.001, .001))
        self.assertLess(p, 1e-9)
        self.assertLess(a, 1e-7)
        with self.assertRaisesRegex(ValueError, "URDF pose mismatch"):
            validate_pose_replay(samples, reversed_binding, (.001, .001))
        frames[-1] = {"body_id": "44444444-4444-4444-4444-444444444444",
                      "frame": "mechalab_body_"+"4"*32, "name": "wrong"}
        with self.assertRaisesRegex(ValueError, "body IDs"):
            list(telemetry(stream(header, lambda item: dict(item, body_poses=poses)), urdf_binding=binding))

    def test_replay_paces_fast_trace_at_simulation_timestamps(self):
        now = [10.]
        delays = []
        def sleep(seconds):
            delays.append(seconds)
            now[0] += seconds
        records = [([], i * PERIOD_NS, [], [], []) for i in range(1, 101)]
        self.assertEqual(list(paced_replay(records, lambda: now[0], sleep)), records)
        self.assertEqual(len(delays), 100)
        self.assertAlmostEqual(sum(delays), 5.)
        self.assertTrue(all(abs(v - .05) < 1e-9 for v in delays))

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
