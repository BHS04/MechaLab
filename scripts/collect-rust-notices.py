#!/usr/bin/env python3
"""Include registry dependency license/notice files with a desktop preview."""
from collections import deque
import json
from pathlib import Path
import shutil
import sys


def main():
    meta = json.load(sys.stdin)
    out = Path(sys.argv[1])
    out.mkdir()
    packages = {pkg["id"]: pkg for pkg in meta["packages"]}
    nodes = {node["id"]: node for node in meta["resolve"]["nodes"]}
    root, = [pkg["id"] for pkg in packages.values() if pkg["name"] == "mechalab-desktop"]
    pending, seen, manifest = deque([root]), set(), []
    while pending:
        identity = pending.popleft()
        if identity in seen:
            continue
        seen.add(identity)
        node = nodes[identity]
        pending.extend(dep["pkg"] for dep in node["deps"]
                       if any(kind["kind"] != "dev" for kind in dep["dep_kinds"]))
        package = packages[identity]
        if package["source"] is None:
            continue
        folder = Path(package["manifest_path"]).parent
        dest = out / f'{package["name"]}-{package["version"]}'
        pattern = ("LICENSE", "LICENCE", "COPYING", "COPYRIGHT", "NOTICE", "UNLICENSE")
        files = {path for path in folder.iterdir() if path.name.upper().startswith(pattern)}
        if package["license_file"]:
            files.add(folder / package["license_file"])
        count = 0
        for path in sorted(files):
            if path.is_file() and path.resolve().is_relative_to(folder.resolve()):
                dest.mkdir(exist_ok=True)
                shutil.copyfile(path, dest / path.name)
                count += 1
        manifest.append((package["name"], package["version"], package["license"], count))
    (out / "INDEX.tsv").write_text("name\tversion\tlicense\tlicense_files\n" +
                                   "".join("\t".join(map(str, row))+"\n" for row in sorted(manifest)))
    if not any(row[0] == "rapier3d-f64" and row[3] for row in manifest):
        raise SystemExit("packaged Rapier license text missing")


if __name__ == "__main__":
    main()
