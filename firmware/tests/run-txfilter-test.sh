#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
vscp="$root/build/_deps/vscp_firmware-src/src"
cjson="$root/managed_components/espressif__cjson/cJSON"
binary=$(mktemp "${TMPDIR:-/tmp}/txfilter-test.XXXXXX")
trap 'rm -f "$binary"' EXIT HUP INT TERM

cc -std=gnu11 -Wall -Wextra -D_VSCP_PROJDEFS_H_ -ffunction-sections -fdata-sections \
  -I "$root/main" -I "$vscp" -I "$cjson" \
  "$root/tests/test_txfilter.c" "$root/tests/txfilter_guid_stub.c" "$root/main/txfilter.c" \
  "$vscp/vscp-firmware-helper.c" "$cjson/cJSON.c" \
  -Wl,--gc-sections -lm -o "$binary"
"$binary"
node "$root/tests/test_txfilter_ui.js"

cc -std=gnu11 -Wall -Wextra -D_VSCP_PROJDEFS_H_ -ffunction-sections -fdata-sections \
  -I "$root/tests/txfilter_stubs" -I "$root/main" -I "$vscp" -I "$cjson" \
  "$root/tests/test_txfilter_store.c" "$root/tests/txfilter_guid_stub.c" \
  "$root/main/txfilter.c" "$root/main/txfilter_store.c" \
  "$vscp/vscp-firmware-helper.c" "$cjson/cJSON.c" \
  -Wl,--gc-sections -lm -o "$binary"
"$binary"
