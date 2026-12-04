"""Build the Loosey Goosey Robotics Arduino boards package (lgr/) and its Boards Manager index.

    python tools/arduino_package.py install    # copy the package into the sketchbook, to try it without a release
    python tools/arduino_package.py release    # write lgr-rp2040-<version>.zip and package_lgr_index.json into releases/
    python tools/arduino_package.py publish    # upload the zip to the v<version> GitHub release and check it downloads

The package borrows the Raspberry Pi Pico core (earlephilhower/arduino-pico) through `build.core=rp2040:rp2040`, and
inherits that core's platform.txt: its build recipes, tools and upload. lgr/platform.txt only sets the name and
version, and boards.txt sets runtime.use_core_platform_path_for_runtime_platform_path so the inherited recipes find
their files in the core's folder. So the package builds with whichever core version the user has installed, from the
minimum the variant checks for. Users install the core from its own Boards Manager index; this index lists only this
package.

The package bundles the LGR library (lgr/libraries/LGR) and copies of Pico PIO USB and Adafruit NeoPixel from
the sketchbook's libraries folder at the versions in BUNDLED. TinyUSB comes with the core.

A package zip is a GitHub release asset, at releases/download/v<version>/lgr-rp2040-<version>.zip. Only the index stays
in releases/, served from https://arduino.looseygooseyrobotics.com by GitHub Pages, which
.github/workflows/pages.yml publishes on every push to main that changes the folder. That keeps the Boards Manager
URL stable while the list of versions grows, and keeps zips out of git history.

Publish in that order, because the index must never name an asset that is not uploaded yet: bump VERSION here and in
lgr/platform.txt, run `release`, run `publish`, then commit and push. The index keeps every earlier version, so a
release never removes one.
"""
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import sys
import urllib.request
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "lgr"
RELEASES = ROOT / "releases"
BUILD = ROOT / "build"

VERSION = "0.2.0"
BUNDLED = {"Pico_PIO_USB": "0.7.3", "Adafruit_NeoPixel": "1.15.5"}
INDEX_URL = "https://arduino.looseygooseyrobotics.com/package_lgr_index.json"
WEBSITE = "https://looseygooseyrobotics.com"
REPO = "looseygooseyrobotics/arduino"

SKETCHBOOK = Path.home() / "Documents/Arduino"


def asset_url(version):
    """The download URL of the package zip attached to the v<version> GitHub release."""
    return f"https://github.com/{REPO}/releases/download/v{version}/lgr-rp2040-{version}.zip"


def stage(dest):
    """The package as it installs: lgr/ plus the bundled libraries."""
    if dest.exists():
        shutil.rmtree(dest)
    shutil.copytree(SRC, dest)
    for name, version in BUNDLED.items():
        lib = SKETCHBOOK / "libraries" / name
        props = (lib / "library.properties").read_text(encoding="utf-8")
        found = re.search(r"^version=(.*)$", props, re.M).group(1).strip()
        if found != version:
            sys.exit(f"{lib} is {found}; BUNDLED wants {version}")
        shutil.copytree(lib, dest / "libraries" / name, ignore=shutil.ignore_patterns(".git*", ".github"))


def install():
    dest = SKETCHBOOK / "hardware/lgr/rp2040"
    stage(dest)
    print(f"installed in {dest}; restart the IDE and pick Tools > Board > Loosey Goosey Robotics > goosebrain")


def release(out):
    platform_txt = (SRC / "platform.txt").read_text(encoding="utf-8")
    found = re.search(r"^version=(.*)$", platform_txt, re.M).group(1).strip()
    if found != VERSION:
        sys.exit(f"lgr/platform.txt says version={found}; VERSION is {VERSION}")
    name = f"lgr-rp2040-{VERSION}.zip"
    archive = out / name
    index_path = out / "package_lgr_index.json"
    previous = []
    if index_path.exists():
        old = json.loads(index_path.read_text(encoding="utf-8"))
        previous = next(p for p in old["packages"] if p["name"] == "lgr")["platforms"]
    if any(p["version"] == VERSION for p in previous):
        sys.exit(f"{VERSION} is already in {index_path}; bump VERSION")
    staged = BUILD / "stage" / f"lgr-rp2040-{VERSION}"
    stage(staged)
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(staged.rglob("*")):
            z.write(p, p.relative_to(staged.parent).as_posix())
    data = archive.read_bytes()

    index = {"packages": [{
        "name": "lgr",
        "maintainer": "Loosey Goosey Robotics",
        "websiteURL": WEBSITE,
        "email": "",
        "help": {"online": WEBSITE},
        "platforms": [{
            "name": "Loosey Goosey Robotics",
            "architecture": "rp2040",
            "version": VERSION,
            "category": "Contributed",
            "url": asset_url(VERSION),
            "archiveFileName": name,
            "checksum": "SHA-256:" + hashlib.sha256(data).hexdigest(),
            "size": str(len(data)),
            "help": {"online": WEBSITE},
            "boards": [{"name": "goosebrain"}],
            # the compiler and upload tools come with the core, which the user installs
            "toolsDependencies": [],
        }] + [{**p, "url": asset_url(p["version"])} for p in previous],
        "tools": [],
    }]}
    index_path.write_text(json.dumps(index, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {archive} ({len(data)} bytes) and {index_path}")


def publish(out, notes_file=None):
    archive = out / f"lgr-rp2040-{VERSION}.zip"
    index_path = out / "package_lgr_index.json"
    if not archive.exists() or not index_path.exists():
        sys.exit(f"run `release` first; {archive} or {index_path} is missing")
    data = archive.read_bytes()
    checksum = "SHA-256:" + hashlib.sha256(data).hexdigest()
    index = json.loads(index_path.read_text(encoding="utf-8"))
    entry = next(
        p for p in index["packages"][0]["platforms"] if p["version"] == VERSION
    )
    if entry["checksum"] != checksum:
        sys.exit(f"{index_path} does not describe {archive}; run `release` again")
    tag = f"v{VERSION}"
    lookup = subprocess.run(
        ["gh", "release", "view", tag, "--repo", REPO], capture_output=True
    )
    if lookup.returncode == 0:
        sys.exit(f"{tag} already has a release; bump VERSION")
    notes = ["--notes-file", str(notes_file)] if notes_file else ["--generate-notes"]
    created = subprocess.run(
        [
            "gh",
            "release",
            "create",
            tag,
            str(archive),
            "--repo",
            REPO,
            "--title",
            f"lgr-rp2040 {VERSION}",
            *notes,
        ]
    )
    if created.returncode != 0:
        sys.exit(f"`gh release create {tag}` failed; run `publish` again once fixed")
    # Boards Manager downloads this URL on install, so prove it serves the zip before the index names it.
    with urllib.request.urlopen(asset_url(VERSION), timeout=60) as response:
        served = hashlib.sha256(response.read()).hexdigest()
    if "SHA-256:" + served != checksum:
        sys.exit(f"{asset_url(VERSION)} serves a different zip than {archive}")
    print(f"published {asset_url(VERSION)}")
    print(f"next: commit {index_path} and push, so {INDEX_URL} names {tag}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("step", choices=["install", "release", "publish"])
    ap.add_argument(
        "--out",
        type=Path,
        default=RELEASES,
        help="release/publish: where the zip and index live (default releases/)",
    )
    ap.add_argument(
        "--notes-file",
        type=Path,
        help="publish: release notes from this file (default: generate them)",
    )
    args = ap.parse_args()
    if args.step == "install":
        install()
        return
    args.out.mkdir(parents=True, exist_ok=True)
    if args.step == "release":
        release(args.out)
    else:
        publish(args.out, args.notes_file)


if __name__ == "__main__":
    main()
