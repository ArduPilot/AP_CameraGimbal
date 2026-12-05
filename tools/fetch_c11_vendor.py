#!/usr/bin/env python3
"""Fetch the stock SkyDroid C11 0.3.8 update and extract the images the build links against.

The images are SkyDroid's published firmware (the URL the SkyDroid Device Helper uses),
checked against pinned SHA-256 values. Nothing is stored in the repository.
"""
import argparse
import hashlib
import io
import os
from pathlib import Path
import tempfile
from urllib.request import urlopen
import zipfile

URL = "http://file.skydroid.xin/camera/c11/0_3_8/update.zip"
ZIP_SHA256 = "caea5851c3c4a30bed9bc7f5e85e7ebd198c73f755770f0bfe454651167a7c6e"
# The appfs image is extracted first so the rootfs, which the Makefile waits for, appears last.
IMAGES = {
    "appfs.jffs2.nor.bin.raw": "336488c648fd5398a0c742da92e998cb43258d42fad86180bd530dfc4b902b3a",
    "rootfs.squash.bin.raw": "7182ff40135b9a1b434cf5c91e532109102c11535220f0288b27e9d80d0069b3",
}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    root = parser.parse_args().destination
    if all((root / name).is_file() and digest((root / name).read_bytes()) == sha for name, sha in IMAGES.items()):
        return
    with urlopen(URL, timeout=60) as response:
        data = response.read()
    if digest(data) != ZIP_SHA256:
        raise ValueError("checksum mismatch for the C11 0.3.8 update.zip")
    root.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        for name, sha in IMAGES.items():
            image = archive.read(name)
            if digest(image) != sha:
                raise ValueError(f"checksum mismatch for {name}")
            with tempfile.NamedTemporaryFile(dir=root, delete=False) as temp:
                temp.write(image)
            os.replace(temp.name, root / name)


if __name__ == "__main__":
    main()
