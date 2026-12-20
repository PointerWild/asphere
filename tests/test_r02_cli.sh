#!/usr/bin/env bash
set -euo pipefail
BIN="$1"; CFG="$2"; BLOCK="$3"; TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT; cd "$TMP"
check_block() {
  set +e; "$BIN" --generate "$@" > run.log 2>&1; rc=$?; set -e
  if [[ $rc -ne 2 ]] || [[ -e outputs/CUSTOMER_VSIM_001_R02_FULL_DIAMETER_SIM_ONLY.nc ]]; then cat run.log; exit 1; fi
}
check_block --config "$BLOCK" --assume-mm-for-simulation --virtual-feed-mm-s 0.1
check_block --config "$CFG" --virtual-feed-mm-s 0.1
check_block --config "$CFG" --assume-mm-for-simulation
sed '/^machining_diameter=/d' "$CFG" > missing.ini
check_block --config missing.ini --assume-mm-for-simulation --virtual-feed-mm-s 0.1
sed 's/^production_approved=false/production_approved=true/' "$CFG" > unsafe.ini
check_block --config unsafe.ini --assume-mm-for-simulation --virtual-feed-mm-s 0.1
"$BIN" --generate --config "$CFG" --assume-mm-for-simulation --virtual-feed-mm-s 0.1
"$BIN" --verify --config "$CFG" --assume-mm-for-simulation --virtual-feed-mm-s 0.1
[[ -e outputs/CUSTOMER_VSIM_001_R02_FULL_DIAMETER_SIM_ONLY.nc ]]
[[ ! -e outputs/CUSTOMER_VSIM_001_SIM_ONLY.cn ]]
echo 'R02 CLI PASS: conditional full run; missing evidence / D19 / unsafe flags rejected'
