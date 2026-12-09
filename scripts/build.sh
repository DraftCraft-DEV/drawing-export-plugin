#!/usr/bin/env bash
# Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
# SPDX-License-Identifier: MIT OR Apache-2.0
# Builds the plugin's component and its installable package, target/drawing-exporter.zip, with the
# NOTICE and licences the linked crates ask a distribution to carry (THIRD-PARTY-LICENSES.txt).
# Needs Rust with the wasm32-unknown-unknown target, wasm-tools, zip and Python 3.
set -euo pipefail
cd "$(dirname "$0")/.."
cargo build --release --target wasm32-unknown-unknown
wasm-tools component new target/wasm32-unknown-unknown/release/drawing_exporter.wasm -o drawing-exporter/drawing-exporter.wasm
rm -f target/drawing-exporter.zip
scripts/third_party.py
(cd drawing-exporter && zip -q ../target/drawing-exporter.zip plugin.json drawing-exporter.wasm) && zip -q target/drawing-exporter.zip NOTICE LICENSE-APACHE LICENSE-MIT && zip -q -j target/drawing-exporter.zip target/THIRD-PARTY-LICENSES.txt
echo "target/drawing-exporter.zip"
