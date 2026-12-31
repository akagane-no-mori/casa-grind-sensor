#!/bin/bash
# Update the firmware over Wi-Fi. The password never appears on the screen or the network
# Generated with Claude (claude-opus-5-6), 2026-12-31 JST / License: MIT
# Usage: ./ota.sh [IP address of the board]
set -e
cd "$(dirname "$0")"
HOST="${1:-casagrind.local}"
BIN=.pio/build/atoms3r-cam/firmware.bin
pio run
read -r -s -p "OTA_PASS: " PASS; echo
NONCE=$(curl -fsS --max-time 10 "http://$HOST/nonce")
# Pass the password through stdin, not as a command argument
AUTH=$(printf '%s' "$PASS" | python3 -c '
import hashlib, hmac, sys
key = sys.stdin.buffer.read()
md5 = hashlib.md5(open(sys.argv[2], "rb").read()).hexdigest()
print(md5, hmac.new(key, (sys.argv[1] + ":" + md5).encode(), hashlib.sha256).hexdigest())
' "$NONCE" "$BIN")
curl --fail-with-body --max-time 120 -H "Expect:" -H "X-MD5: ${AUTH% *}" -H "X-OTA-Auth: ${AUTH#* }" \
  --data-binary @"$BIN" "http://$HOST/update"
