"""Reproduce the minimal dependency closure from a reviewed Desk commit, without downloading at build time."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parent
DEST = ROOT / "upstream"
MANIFEST = ROOT / "sources.json"
SOURCES = ("controller_registry", "trajectory_drive_registry", "position_motion",
           "motor_control", "object_detection", "rgb_target", "visual_pick")
CONFIGS = ("object_detection", "visual_pick")


def hashes():
    return {p.relative_to(DEST).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(DEST.rglob("*")) if p.is_file()}


def sync(repo, revision):
    if not re.fullmatch("[0-9a-f]{40}", revision):
        raise ValueError("Pass the full reviewed git commit")
    queue = ["src/" + name + ".cpp" for name in SOURCES]
    queue += ["config/" + name + ".json" for name in CONFIGS]
    queue += ["test/test_" + name + ".cpp" for name in
              ("object_detection", "object_detection_core", "rgb_target", "visual_pick")]
    files = {}
    while queue:
        path = queue.pop()
        if path in files:
            continue
        content = subprocess.check_output(
            ["git", "-C", repo, "show", revision + ":bridge/easy_debug_bridge/" + path])
        files[path] = content
        for name in re.findall(r'^#\s*include\s+"(?:easy_debug_bridge/)?([a-zA-Z0-9_]+\.hpp)"',
                               content.decode(), re.M):
            queue.append("include/easy_debug_bridge/" + name)
    extra = set(hashes()) - set(files)
    if extra:
        raise ValueError("Remove obsolete upstream files after review: " + str(extra))
    for path, data in files.items():
        dest = DEST / path
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(data)
    MANIFEST.write_text(json.dumps({"commit": revision, "sha256": hashes()}, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--desk")
    parser.add_argument("--commit")
    args = parser.parse_args()
    if args.verify:
        if not hashes() or json.loads(MANIFEST.read_text())["sha256"] != hashes():
            raise SystemExit("Native sources differ from reviewed manifest")
    elif args.desk and args.commit:
        sync(args.desk, args.commit)
    else:
        parser.error("Use --verify or --desk PATH --commit SHA")
