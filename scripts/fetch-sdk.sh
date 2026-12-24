#!/usr/bin/env bash
set -euo pipefail
mkdir -p sdk
curl -sSL https://api.battle.training/sdk/arena-sim.mjs -o sdk/arena-sim.mjs
curl -sSL https://api.battle.training/sdk/local-test.mjs -o sdk/local-test.mjs
curl -sSL https://api.battle.training/starters/controller-urban.js -o sdk/starter-urban.js
echo "Downloaded official battle.training SDK files into ./sdk/"
