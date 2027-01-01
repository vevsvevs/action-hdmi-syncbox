#!/bin/sh
# Run with ESPHome on PATH and a populated secrets.yaml alongside the profile.
set -eu
cd "$(dirname "$0")/.."
profile=hdmi_syncbox.yaml
tmp=$(mktemp ./syncbox-check.XXXXXX.yaml)
trap 'rm -f "$tmp"' EXIT
trap 'exit 1' HUP INT TERM

expect_rejection() {
  reason=$1
  shift
  if output=$(esphome "$@" config "$tmp" 2>&1); then
    echo "Expected rejection: $reason" >&2
    exit 1
  fi
  if ! printf '%s\n' "$output" | grep -Fq "$reason"; then
    printf 'Missing diagnostic: %s\n' "$reason" >&2
    printf '%s\n' "$output" | tail -n 25 >&2
    exit 1
  fi
}

esphome -s udp_from 192.0.2.7 config "$profile" >/dev/null
cp "$profile" "$tmp"
expect_rejection "is not a valid IPv4 address" -s udp_from invalid

# The stock 16 x 16 RGB grid needs exactly 768 bytes.
sed '/^  video:$/a\
    frame_size: 767' "$profile" >"$tmp"
expect_rejection "frame_size must fit the stock RGB grid"

sed '/^  video:$/i\
  ambilight: {black_level: 100, white_level: 100}' "$profile" >"$tmp"
expect_rejection "white_level must be greater than black_level"

sed 's/^  hardware_uart:.*/  hardware_uart: UART2/; s/^  baud_rate:.*/  baud_rate: 115200/' "$profile" >"$tmp"
expect_rejection "The strip uses UART2"

# Assign the physical button to native UART and capture pins in turn.
for pin in P0 P1 P14 P15 P16 P17; do
  sed "s/^      number: P26.*/      number: $pin/" "$profile" >"$tmp"
  expect_rejection "$pin is reserved for the Sync Box"
done
