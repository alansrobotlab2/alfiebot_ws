#!/bin/sh
# Build usb_guard.cpp for the host against test/stub and run every scenario.
set -e
cd "$(dirname "$0")"
out=$(mktemp)
trap 'rm -f "$out"' EXIT
g++ -std=c++17 -Wall -Wextra -I stub -I .. test_usb_guard.cpp ../usb_guard.cpp -o "$out"
rc=0
for s in 1 2 3 4 5 6; do
    "$out" "$s" || rc=1
done
exit $rc
