"""Check the RealMan snapshot offline, or fetch missing files with --fetch."""
import argparse
import hashlib
from pathlib import Path
import subprocess
import tempfile
from urllib.parse import quote

MANIFEST = Path(__file__).with_name("rm75_6f.sha256")
ROOT = MANIFEST.parents[1] / "third_party" / "RM75-6F"
REVISIONS = {
    "RM_API2": "a810b9fdea29e3567c5e9155794e6ef9cc17be62",
    "rm_models": "cff49bb40f5ed0728505c03bff0e521a0dc21acd",
    "ros2_rm_robot": "5f6c295d4f181c8428302e211e9cb53a4c3983bf",
}


def check(path, digest):
    return path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest


def restore(relative, digest):
    repo, name = relative.split("/", 1)
    url = f"https://raw.githubusercontent.com/RealManRobot/{repo}/{REVISIONS[repo]}/{quote(name)}"
    target = ROOT / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        download = Path(tmp) / "download"
        subprocess.run(["curl", "-fsSL", "--retry", "3", "--max-time", "300",
                        "-o", str(download), url], check=True)
        if not check(download, digest):
            raise SystemExit(f"SHA-256 mismatch: {relative}")
        target.hardlink_to(download)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fetch", action="store_true", help="download missing files only")
    args = parser.parse_args()
    if args.fetch:
        ROOT.mkdir(parents=True, exist_ok=True)
        (ROOT / "COLCON_IGNORE").touch()
    errors = []
    entries = MANIFEST.read_text(encoding="utf-8").splitlines()
    for line in entries:
        digest, relative = line.split("  ", 1)
        path = ROOT / relative
        if not path.resolve().is_relative_to(ROOT.resolve()):
            raise SystemExit(f"Invalid path: {relative}")
        if args.fetch and not path.exists():
            restore(relative, digest)
        if not check(path, digest):
            errors.append(relative)
    if errors:
        raise SystemExit(f"{len(errors)} missing or modified files:\n" + "\n".join(errors))
    print(f"Verified {len(entries)} files in {ROOT}")


if __name__ == "__main__":
    main()
