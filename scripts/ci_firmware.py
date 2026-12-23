#!/usr/bin/env python3
"""CI helper for the XIAO nRF52840 firmware.

  ci_firmware.py check   refuse to build unless the CH flow safety cap is exactly 65 C
  ci_firmware.py pack    copy the OTA package to dist/ and describe it in dist/versione.json

Everything is standard library. Run from anywhere: paths are relative to the repository.
"""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CAP_C = 65
CAP_NAME = "OT_CH_SAFE_MAX_C"
CAP_HEADER = "lib/ot_core/opentherm_mitm.h"
PIO_ENV = "xiao_nrf52840"
CODE_SUFFIXES = {".h", ".hpp", ".c", ".cpp", ".ino", ".ini", ".py", ".json"}
CODE_DIRS = ("src", "lib", "include", "boards", "scripts")

# Behaviour of the clamp, compiled from the real header with the host compiler
HOST_TEST = """
#include <math.h>
#include <stdio.h>
#include "opentherm_mitm.h"
static_assert(OT_CH_SAFE_MAX_C == %d, "unexpected CH flow cap");
int main() {
  const float cap = %d.0f;
  if (otSafeFlow(cap + 0.5f) != cap) { puts("just above the cap is not clamped"); return 1; }
  if (otSafeFlow(90.0f) != cap)      { puts("90 C is not clamped"); return 1; }
  if (otSafeFlow(INFINITY) != cap)   { puts("infinity is not clamped"); return 1; }
  if (otSafeFlow(NAN) != 0.0f)       { puts("NaN is not turned into 0"); return 1; }
  if (otSafeFlow(50.0f) != 50.0f)    { puts("a normal value is changed"); return 1; }
  return 0;
}
""" % (CAP_C, CAP_C)


def fail(msg):
    print("::error::" + msg)
    sys.exit(1)


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def check_sources(root):
    """The cap must be defined once, in its header, as 65, and nowhere else overridden."""
    header = strip_comments((root / CAP_HEADER).read_text(encoding="utf-8"))
    values = re.findall(r"^\s*#\s*define\s+%s\s+(.+?)\s*$" % CAP_NAME, header, flags=re.M)
    if values != [str(CAP_C)]:
        fail("%s must define %s once, as %d (found: %s)" % (CAP_HEADER, CAP_NAME, CAP_C, values))

    files = [p for p in root.glob("*") if p.is_file()]
    for name in CODE_DIRS:
        files += [p for p in (root / name).rglob("*") if p.is_file()]
    skip = {(root / CAP_HEADER).resolve(), Path(__file__).resolve()}
    for path in files:
        if path.suffix not in CODE_SUFFIXES or path.resolve() in skip:
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        if path.suffix in {".h", ".hpp", ".c", ".cpp", ".ino"}:
            text = strip_comments(text)
        if CAP_NAME in text:
            fail("%s mentions %s: the cap may only be set in %s"
                 % (path.relative_to(root), CAP_NAME, CAP_HEADER))


def check_behaviour(root):
    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        fail("no host C++ compiler: the cap behaviour cannot be checked")
    with tempfile.TemporaryDirectory() as tmp:
        src, exe = Path(tmp) / "cap.cpp", Path(tmp) / "cap"
        src.write_text(HOST_TEST, encoding="utf-8")
        cmd = [compiler, "-std=c++17", "-w", "-I", str(root / "lib/ot_core"), str(src), "-o", str(exe)]
        if subprocess.run(cmd).returncode != 0:
            fail("the cap test does not compile")
        if subprocess.run([str(exe)]).returncode != 0:
            fail("the CH flow cap does not behave as expected")


def check(root=ROOT):
    check_sources(root)
    check_behaviour(root)
    print("CH flow cap: %d C, checked" % CAP_C)


def pack(root=ROOT):
    commit = os.environ.get("GITHUB_SHA", "")
    run = os.environ.get("GITHUB_RUN_NUMBER", "")
    if not re.fullmatch(r"[0-9a-f]{40}", commit) or not run.isdigit():
        fail("GITHUB_SHA or GITHUB_RUN_NUMBER missing: run this from GitHub Actions")

    package = root / ".pio" / "build" / PIO_ENV / "firmware.zip"
    if not package.is_file():
        fail("%s not found" % package.relative_to(root))
    # An OTA package is a zip with manifest.json, one .bin and one .dat
    with zipfile.ZipFile(package) as z:
        if z.testzip() is not None:
            fail("firmware.zip is damaged")
        manifest = json.loads(z.read("manifest.json"))["manifest"]
        if set(manifest) - {"dfu_version"} != {"application"}:
            fail("firmware.zip must update the application only, not bootloader or SoftDevice")
        image = z.getinfo(manifest["application"]["bin_file"]).file_size
        z.getinfo(manifest["application"]["dat_file"])

    dist = root / "dist"
    shutil.rmtree(dist, ignore_errors=True)
    dist.mkdir()
    shutil.copyfile(package, dist / "firmware.zip")
    data = (dist / "firmware.zip").read_bytes()
    info = {
        "app": "opentherm-mitm",
        "chip": "nrf52840",
        "versione": "%s-%s" % (run, commit[:7]),
        "commit": commit,
        "run": int(run),
        "byte": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "tetto_c": CAP_C,
        "immagine_byte": image,
    }
    (dist / "versione.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    actions = {"check": check, "pack": pack}
    if len(sys.argv) != 2 or sys.argv[1] not in actions:
        sys.exit(__doc__)
    actions[sys.argv[1]]()
