#!/bin/bash
# Fetch the README sample bag loop_simple.bag (Google Drive) into $1 (default /data).
set -e
DIR=${1:-/data}; mkdir -p "$DIR"
[ -s "$DIR/loop_simple.bag" ] && { echo "[fetch] $DIR/loop_simple.bag exists"; exit 0; }
cd "$DIR" && gdown 1rXRzbiZYeFtCWhmwCj8OuZaUUkGCsNrM -O loop_simple.bag
ls -la "$DIR/loop_simple.bag"
