#!/usr/bin/env bash
# Install (or with --remove, uninstall) the zram swap service. Takes effect at once and
# at every boot. Run as your normal user; it asks for the sudo password.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
bin=/usr/local/sbin/alfie-zram-swap
unit=/etc/systemd/system/alfie-zram-swap.service
conf=/etc/sysctl.d/95-alfie-zram-swap.conf

if [[ "${1:-}" == "--remove" ]]; then
  sudo systemctl disable alfie-zram-swap 2>/dev/null || true
  # Needs enough free RAM to take back whatever is swapped out.
  [[ -x "$bin" ]] && sudo "$bin" stop
  sudo systemctl stop alfie-zram-swap 2>/dev/null || true
  sudo rm -f "$unit" "$bin" "$conf"
  sudo systemctl daemon-reload
  sudo sysctl -q vm.swappiness=60 vm.page-cluster=3   # kernel defaults
  echo "removed"
  exit 0
fi

sudo install -D -m 755 "$here/alfie-zram-swap.sh" "$bin"
sudo install -D -m 644 "$here/alfie-zram-swap.service" "$unit"
sudo install -D -m 644 "$here/95-alfie-zram-swap.conf" "$conf"
sudo sysctl -q -p "$conf"
sudo systemctl daemon-reload
sudo systemctl enable alfie-zram-swap
sudo systemctl restart alfie-zram-swap

echo
swapon --show
echo "swappiness=$(cat /proc/sys/vm/swappiness) page-cluster=$(cat /proc/sys/vm/page-cluster)"
