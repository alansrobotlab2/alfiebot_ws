#!/usr/bin/env bash
# Install (or with --remove, uninstall) the larger UDP receive buffers for DDS.
# Set at once and at every boot, but a running node keeps its old buffers until it
# is restarted. Run as your normal user; it asks for the sudo password.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
conf=/etc/sysctl.d/95-alfie-dds-buffers.conf

if [[ "${1:-}" == "--remove" ]]; then
  sudo rm -f "$conf"
  sudo sysctl -q net.core.rmem_default=212992 net.core.rmem_max=212992   # kernel defaults
  echo "removed"
  exit 0
fi

sudo install -D -m 644 "$here/95-alfie-dds-buffers.conf" "$conf"
sudo sysctl -q -p "$conf"
sysctl net.core.rmem_max net.core.rmem_default
echo "restart the alfie services (or reboot) for running nodes to use it"
