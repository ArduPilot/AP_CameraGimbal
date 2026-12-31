#!/bin/sh
# Optional AprilTag landing target detector; not part of `make dependencies`.
set -eu
root=${1:-build/deps/apriltag}
version=3.4.3
sha=a5f890a1406469fde4dabf92042072cac68b38db9b4aaf78316aca7c5fc2c9d8
mkdir -p "$(dirname "$root")"
# Separate recursive makes can reach this rule together. Keep the lock outside
# the published tree and recheck the cache after acquiring it.
exec 9>"$root.lock"
python3 -c 'import fcntl; fcntl.flock(9, fcntl.LOCK_EX)'
if [ -f "$root/.apcam-version" ] && [ "$(cat "$root/.apcam-version")" = "$version" ] &&
   [ -f "$root/apriltag.h" ] && [ -f "$root/tag36h11.c" ]; then exit 0; fi
if [ -e "$root" ]; then
    echo "Unverified apriltag directory: $root (move it aside before bootstrapping)" >&2
    exit 1
fi
tmp=$(mktemp -d "$(dirname "$root")/.apriltag.XXXXXX")
trap 'rm -rf "$tmp"' EXIT
trap 'exit 1' HUP INT TERM
curl -fLsS --retry 3 "https://codeload.github.com/AprilRobotics/apriltag/tar.gz/refs/tags/v$version" -o "$tmp/source.tar.gz"
printf '%s  %s\n' "$sha" "$tmp/source.tar.gz" | sha256sum -c -
mkdir "$tmp/source"
tar -xzf "$tmp/source.tar.gz" -C "$tmp/source" --strip-components=1
printf '%s\n' "$version" > "$tmp/source/.apcam-version"
mv "$tmp/source" "$root"
