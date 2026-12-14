#!/usr/bin/env bash
# Remove Alfie's bringup user services: stops everything, disables it and
# deletes what install.sh put in ~/.config/systemd/user and ~/.local/bin.
# Bringup then runs only by hand: ros2 launch alfie_bringup alfie_bringup.py
set -uo pipefail

UNIT_DIR="$HOME/.config/systemd/user"

systemctl --user stop alfie.target 2>/dev/null
for u in $(systemctl --user list-unit-files 'alfie@*' 'alfie.target' --no-legend 2>/dev/null | awk '{print $1}'); do
  systemctl --user disable "$u" 2>/dev/null
done
# Instances enabled from the template leave links behind.
rm -rf "$UNIT_DIR/alfie.target.wants"
rm -f "$UNIT_DIR/alfie@.service" "$UNIT_DIR/alfie.target"
rm -rf "$UNIT_DIR"/alfie@*.service.d
[ -L "$HOME/.local/bin/alfie" ] && rm -f "$HOME/.local/bin/alfie"
systemctl --user daemon-reload
systemctl --user reset-failed 'alfie@*' 2>/dev/null
echo "Alfie user services removed."
