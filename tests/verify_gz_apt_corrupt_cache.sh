#!/bin/bash
# Run as root in a fresh ros:jazzy-ros-base container.
set -euo pipefail
case "${1:-control.tar}" in
  control.tar) member=control.tar; check=--ctrl-tarfile ;;
  data.tar) member=data.tar; check=--fsys-tarfile ;;
  *) echo 'Usage: verify_gz_apt_corrupt_cache.sh [control.tar|data.tar]' >&2; exit 2 ;;
esac
cd /slot/source
cat /slot/revision.json
mapfile -t packages < .github/scripts/gz-apt-packages.txt
export DEBIAN_FRONTEND=noninteractive
rm -f /etc/apt/apt.conf.d/docker-clean
apt-get -o APT::Update::Error-Mode=any update
apt-get install -y --no-install-recommends --download-only "${packages[@]}"
cd /var/cache/apt/archives
sha256sum -- *.deb > /tmp/gazebo-archives.sha256
archive_count=$(wc -l < /tmp/gazebo-archives.sha256)
printf 'Seeded archives: %s\n' "$archive_count"

# Time the healthy-cache checks separately from network and installation.
validation_limit=30
TIMEFORMAT="Validated $archive_count archives in %3R s (limit: $validation_limit s)"
if time timeout "${validation_limit}s" bash -ec '
  for deb in ./*.deb; do
    dpkg-deb --ctrl-tarfile "$deb" >/dev/null
    dpkg-deb --fsys-tarfile "$deb" >/dev/null
  done
'; then
  :
else
  status=$?
  printf 'Archive validation failed (exit %d, limit: %d s)\n' "$status" "$validation_limit" >&2
  exit "$status"
fi

set -- ros-jazzy-controller-manager_*.deb
[[ $# == 1 && -f "$1" ]]
python3 - "$1" "$member" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
archive = bytearray(path.read_bytes())
member = sys.argv[2].encode()
assert archive.startswith(b"!<arch>\n")
offset = 8
while offset < len(archive):
    header = archive[offset:offset + 60]
    size = int(header[48:58])
    offset += 60
    if header.startswith(member):
        archive[offset + size // 2] ^= 0xff
        break
    offset += size + size % 2
else:
    raise AssertionError(f"Missing {member!r} archive")
original_size = path.stat().st_size
assert path.write_bytes(archive) == original_size == path.stat().st_size
print(f"Corrupted {sys.argv[2]} in {path.name}, keeping {original_size} bytes")
PY
if dpkg-deb "$check" "$1" >/dev/null 2>&1; then
  echo 'Fixture corruption was not detected' >&2
  exit 1
fi
echo 'Starting installer with one corrupt archive'
SECONDS=0
status=0
bash /slot/source/.github/scripts/gz-apt-install.sh || status=$?
audit=$(dpkg --audit)
printf 'Installer exit %d after %d s, dpkg audit lines: %d\n' "$status" "$SECONDS" "$(printf '%s' "$audit" | awk 'END {print NR}')"
((status == 0)) || exit "$status"
[[ -z "$audit" ]]
sha256sum --check --quiet /tmp/gazebo-archives.sha256
[[ $(find . -maxdepth 1 -name '*.deb' | wc -l) == "$archive_count" ]]
for package in "${packages[@]}"; do
  [[ $(dpkg-query -W -f='${Status}' "$package") == 'install ok installed' ]]
done
echo 'All requested packages installed and all archive checksums match'
