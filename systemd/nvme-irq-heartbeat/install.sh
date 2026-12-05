#!/usr/bin/env bash
# Install (or with --remove, uninstall) the NVMe lost-interrupt heartbeat as a
# systemd user service. No root needed, except once for `loginctl enable-linger`.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
lib="$HOME/.local/lib/nvme-irq-heartbeat"
unit="$HOME/.config/systemd/user/nvme-irq-heartbeat.service"

if [[ "${1:-}" == "--remove" ]]; then
  systemctl --user disable --now nvme-irq-heartbeat || true
  rm -f "$unit"
  rm -rf "$lib"
  systemctl --user daemon-reload
  echo "removed"
  exit 0
fi

install -D -m 644 "$here/nvme_irq_heartbeat.py" "$lib/nvme_irq_heartbeat.py"
install -D -m 644 "$here/nvme-irq-heartbeat.service" "$unit"
systemctl --user daemon-reload
systemctl --user enable nvme-irq-heartbeat
systemctl --user restart nvme-irq-heartbeat

if [[ "$(loginctl show-user "$USER" -p Linger --value)" != "yes" ]]; then
  echo "WARNING: linger is off, so the service only runs while $USER is logged in."
  echo "         Turn it on with: sudo loginctl enable-linger $USER"
fi
systemctl --user --no-pager status nvme-irq-heartbeat | head -5
