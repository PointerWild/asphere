#!/usr/bin/env bash
set -euo pipefail
BIN="$1"
CONFIG="$2"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
cd "$TMP"

set +e
"$BIN" --generate --config "$CONFIG" --virtual-feed-mm-s 0.1 > no_unit.log 2>&1
RC1=$?
set -e
if [[ "$RC1" -ne 2 ]]; then cat no_unit.log; echo "expected exit 2 without unit assumption, got $RC1" >&2; exit 1; fi
if [[ -e outputs/CUSTOMER_VSIM_001_SIM_ONLY.cn ]]; then echo "CN unexpectedly created without unit assumption" >&2; exit 1; fi

set +e
"$BIN" --generate --config "$CONFIG" --assume-mm-for-simulation > no_feed.log 2>&1
RC2=$?
set -e
if [[ "$RC2" -ne 2 ]]; then cat no_feed.log; echo "expected exit 2 without feed, got $RC2" >&2; exit 1; fi
if [[ -e outputs/CUSTOMER_VSIM_001_SIM_ONLY.cn ]]; then echo "CN unexpectedly created without feed" >&2; exit 1; fi

echo "PASS fail-closed CLI: no CN without explicit unit assumption and radial feed"
