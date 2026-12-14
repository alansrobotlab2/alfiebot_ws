#!/usr/bin/env bash
# alfienet: turn Alfie's WiFi into the "alfienet" access point (192.168.5.1,
# password alfienet) for working away from the home router.
#
#   sudo ./alfienet.sh        (from the serial console or tmux: the WiFi
#                              connection you are on goes away)
#
# Ctrl+C, a kill, or the hotspot dying on its own all end the same way: the
# WiFi goes back to NetworkManager and reconnects to its usual network. No
# reboot needed.

IFACE=wlP1p1s0
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$EUID" -ne 0 ]; then
  exec sudo "$0" "$@"
fi

restore() {
  trap - EXIT INT TERM HUP
  echo
  echo "alfienet: hotspot stopped, restoring WiFi..."
  systemctl start NetworkManager
  # nmcli only answers once NetworkManager is up.
  for _ in $(seq 1 20); do
    nmcli -t general status >/dev/null 2>&1 && break
    sleep 0.5
  done
  # Hand the device back in case it was left unmanaged, then join whichever
  # saved network is in range (the home WiFi).
  nmcli device set "$IFACE" managed yes
  if nmcli device connect "$IFACE"; then
    echo "alfienet: WiFi restored: $(nmcli -t -f GENERAL.CONNECTION device show "$IFACE" | cut -d: -f2-)"
  else
    echo "alfienet: NetworkManager is back but $IFACE did not connect;" \
         "try: nmcli device wifi list; nmcli device connect $IFACE" >&2
  fi
}
# EXIT runs restore once whichever way the script ends; the signal traps
# only turn a signal into an exit (bash runs them after lnxrouter, which
# cleans up its own hostapd/dnsmasq on Ctrl+C, has exited).
trap restore EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

systemctl stop NetworkManager

nmcli device disconnect "$IFACE"

nmcli device set "$IFACE" managed no

pkill dnsmasq

"$DIR/lnxrouter" \
     -n \
     --ap "$IFACE" alfienet \
     -p alfienet \
     --freq-band 2.4 \
     -c 1 \
     --country US \
     --ieee80211n \
     --ht-capab '[HT40+][SHORT-GI-20][SHORT-GI-40]' \
     -g 192.168.5.1
