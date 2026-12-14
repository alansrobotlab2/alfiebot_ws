#!/usr/bin/env bash
# Compressed swap in RAM (zram) for the Orin. Installed as /usr/local/sbin/alfie-zram-swap
# and run by alfie-zram-swap.service; see install.sh.
#
#   alfie-zram-swap start   create the device and swap on it (no-op if one is active)
#   alfie-zram-swap stop    swap off and free the device (pulls its pages back into RAM)
#
# ZRAM_SIZE is the uncompressed capacity; the RAM it costs is what the stored pages
# compress to. ZRAM_ALGO must be one the kernel has (this L4T kernel: lzo-rle, lzo, zstd;
# no lz4). lzo-rle is the fastest, which matters more here than the ratio.
set -euo pipefail
size="${ZRAM_SIZE:-8G}"
algo="${ZRAM_ALGO:-lzo-rle}"

active() { swapon --noheadings --raw --show=NAME | grep '^/dev/zram' || true; }

case "${1:-}" in
  start)
    if [[ -n "$(active)" ]]; then
      echo "zram swap already active: $(active | tr '\n' ' ')"
      exit 0
    fi
    modprobe zram
    dev="$(zramctl --find --size "$size" --algorithm "$algo")"
    mkswap --label alfie-zram "$dev" >/dev/null
    # Priority above any disk swap added later, so the fast device fills first.
    swapon --priority 100 "$dev"
    echo "zram swap on $dev: $size, $algo"
    ;;
  stop)
    for dev in $(active); do
      swapoff "$dev"
      zramctl --reset "$dev"
      echo "zram swap off: $dev"
    done
    ;;
  *)
    echo "usage: $0 start|stop" >&2
    exit 2
    ;;
esac
