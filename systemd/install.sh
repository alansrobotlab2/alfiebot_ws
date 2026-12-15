#!/usr/bin/env bash
# Install Alfie's bringup as user services (no sudo): copies systemd/user/*
# into ~/.config/systemd/user, links the `alfie` command into ~/.local/bin,
# and enables alfie.target plus every group so they start at boot.
# Rerun after editing anything in systemd/user. Does not start anything:
# stop a manual bringup first, then `alfie start`.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_DIR="$HOME/.config/systemd/user"
ALL_GROUPS=(hw init camera odom audio foxglove groot_server groot agent perception depth nav episode_manager servotool gesture_editor)

if [ "$EUID" -eq 0 ]; then
  echo "Run as alfie, not root: these are user services." >&2; exit 1
fi

mkdir -p "$UNIT_DIR" "$HOME/.local/bin"
cp "$HERE/user/alfie@.service" "$HERE/user/alfie.target" "$UNIT_DIR/"
for d in "$HERE"/user/*.service.d; do
  [ -d "$d" ] || continue
  mkdir -p "$UNIT_DIR/$(basename "$d")"
  cp "$d"/*.conf "$UNIT_DIR/$(basename "$d")/"
done
ln -sf "$HERE/alfie" "$HOME/.local/bin/alfie"
echo "Installed units into $UNIT_DIR; 'alfie' -> $HOME/.local/bin/alfie"

systemctl --user daemon-reload
systemctl --user enable alfie.target
for g in "${ALL_GROUPS[@]}"; do
  systemctl --user enable "alfie@$g.service"
done

# The user manager (and so alfie.target) only runs at boot without a login
# when linger is on.
if [ "$(loginctl show-user "$USER" -P Linger 2>/dev/null)" != "yes" ]; then
  echo
  echo "Linger is off, so nothing starts at boot until you log in. Turn it on once:"
  echo "  sudo loginctl enable-linger $USER"
fi

# The old all-in-one system service would start a second copy of everything.
if systemctl is-enabled --quiet alfiebot.service 2>/dev/null; then
  echo
  echo "The old system service alfiebot.service is still enabled. Remove it:"
  echo "  sudo systemctl disable --now alfiebot.service && sudo rm /etc/systemd/system/alfiebot.service"
fi

echo
echo "Enabled alfie.target and all groups (they start at boot)."
echo "Start now with 'alfie start' once no manual bringup is running; 'alfie status' to check."
