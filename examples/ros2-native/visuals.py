"""Load the bounded local CAD-mesh export used by the optional ROS view."""
import hashlib
import json
import math
from pathlib import Path
import re
import stat

HEX = r"[0-9a-f]{64}"
UUID = r"[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}"


def load_visual_scene(directory):
    root = Path(directory).resolve(strict=True)
    path = root / "visuals.json"
    if not stat.S_ISREG(path.lstat().st_mode) or path.stat().st_size > 32_768:
        raise ValueError("visuals.json must be a bounded regular file")
    doc = json.loads(path.read_bytes())
    if not isinstance(doc, dict) or doc.get("schema") != "mechalab.native-visuals.v1":
        raise ValueError("unsupported saved CAD visual metadata")
    revision, meshes = doc.get("manifest_sha256"), doc.get("meshes")
    if (not isinstance(revision, str) or not re.fullmatch(HEX, revision)
            or not isinstance(meshes, list) or not 1 <= len(meshes) <= 24):
        raise ValueError("invalid saved project digest or mesh count")
    frames, verified = set(), {}
    for spec in meshes:
        if not isinstance(spec, dict):
            raise ValueError("invalid visual mesh record")
        frame, body_id, name, file, digest, rgba = (
            spec.get(k) for k in ("frame", "body_id", "name", "file", "sha256", "rgba")
        )
        if (not isinstance(body_id, str) or not re.fullmatch(UUID, body_id)
                or frame != "mechalab_body_" + body_id.replace("-", "") or frame in frames
                or not isinstance(name, str)
                or not isinstance(file, str) or not re.fullmatch(r"mesh_[0-9a-f]{32}\.obj", file)
                or not isinstance(digest, str) or not re.fullmatch(HEX, digest)
                or not isinstance(rgba, list) or len(rgba) != 4
                or any(type(v) not in (float, int) or not math.isfinite(v) or not 0 <= v <= 1 for v in rgba)):
            raise ValueError("invalid or repeated CAD visual mesh")
        local = root / file
        if file not in verified:
            if not stat.S_ISREG(local.lstat().st_mode) or not 0 < local.stat().st_size <= 8_000_000:
                raise ValueError("CAD mesh export must be a bounded regular file")
            verified[file] = hashlib.sha256(local.read_bytes()).hexdigest()
        if verified[file] != digest:
            raise ValueError("CAD mesh digest does not match the export")
        spec["uri"] = local.as_uri()
        frames.add(frame)
    return revision, meshes
