#!/bin/bash
set -euo pipefail

mapfile -t packages < "$(dirname "$0")/gz-apt-packages.txt"
apt_options=(-o Acquire::Retries=0 -o Acquire::http::Timeout=20 -o Acquire::https::Timeout=20)
install_options=(-y --no-install-recommends)
export DEBIAN_FRONTEND=noninteractive

# The container normally deletes downloaded archives after each apt operation.
rm -f /etc/apt/apt.conf.d/docker-clean

download_packages() {
  timeout --kill-after=5s 110s apt-get "${apt_options[@]}" install "${install_options[@]}" --download-only "${packages[@]}"
}

fetch_packages() {
  local mirror=$1 source
  for source in /etc/apt/sources.list /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; do
    [ -f "$source" ] || continue
    sed -i -E "s#https?://(azure\.archive|archive|security)\.ubuntu\.com/ubuntu#http://$mirror/ubuntu#g" "$source" || return
  done

  # Reserve time for dpkg and only retry the operations that use the network.
  timeout --kill-after=5s 60s apt-get "${apt_options[@]}" -o APT::Update::Error-Mode=any update &&
    download_packages
}

if ! fetch_packages azure.archive.ubuntu.com; then
  echo '::warning::Gazebo apt fetch failed; retrying with archive.ubuntu.com for Ubuntu packages'
  if ! fetch_packages archive.ubuntu.com; then
    echo '::error::Gazebo apt fetch failed on both Ubuntu mirrors'
    exit 1
  fi
fi

# APT can accept a same-size cached archive and discover corruption only
# during unpacking, after dpkg has already modified the installation.
bad_archives=0
for deb in /var/cache/apt/archives/*.deb; do
  [ -e "$deb" ] || continue
  if ! dpkg-deb --ctrl-tarfile "$deb" >/dev/null 2>&1 || ! dpkg-deb --fsys-tarfile "$deb" >/dev/null 2>&1; then
    echo "::warning::Discarding corrupt Gazebo apt archive: ${deb##*/}"
    rm -f -- "$deb"
    bad_archives=1
  fi
done
if ((bad_archives)); then
  download_packages
fi

apt-get install "${install_options[@]}" --no-download "${packages[@]}"
# Drop superseded archives before saving a new weekly cache.
apt-get autoclean
