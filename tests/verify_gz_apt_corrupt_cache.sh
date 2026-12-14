#!/bin/bash
# Run as root in a fresh ros:jazzy-ros-base container.
set -euo pipefail
cd /slot/source
cat /slot/revision.json
mapfile -t packages < .github/scripts/gz-apt-packages.txt
export DEBIAN_FRONTEND=noninteractive
rm -f /etc/apt/apt.conf.d/docker-clean
apt-get -o APT::Update::Error-Mode=any update
apt-get install -y --no-install-recommends --download-only "${packages[@]}"
cd /var/cache/apt/archives
sha256sum -- *.deb > /tmp/gazebo-archives.sha256
printf 'Seeded archives: %s\n' "$(wc -l < /tmp/gazebo-archives.sha256)"
set -- ros-jazzy-controller-manager_*.deb
[[ $# == 1 && -f "$1" ]]
python3 - "$1" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
archive = bytearray(path.read_bytes())
assert archive.startswith(b"!<arch>\n")
offset = 8
while offset < len(archive):
    header = archive[offset:offset + 60]
    size = int(header[48:58])
    offset += 60
    if header.startswith(b"data.tar"):
        archive[offset + size // 2] ^= 0xff
        break
    offset += size + size % 2
else:
    raise AssertionError("Missing data archive")
original_size = path.stat().st_size
assert path.write_bytes(archive) == original_size == path.stat().st_size
print(f"Corrupted {path.name}, keeping {original_size} bytes")
PY
if dpkg-deb --fsys-tarfile "$1" >/dev/null 2>&1; then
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
[[ $(find . -maxdepth 1 -name '*.deb' | wc -l) == "$(wc -l < /tmp/gazebo-archives.sha256)" ]]
for package in "${packages[@]}"; do
  [[ $(dpkg-query -W -f='${Status}' "$package") == 'install ok installed' ]]
done
echo 'All requested packages installed and all archive checksums match'
