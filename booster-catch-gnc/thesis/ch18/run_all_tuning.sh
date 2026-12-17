#!/bin/sh
# Tune C, B and S one after the other (2 cores). Logs in thesis/ch18/tuning/.
cd "$(dirname "$0")/../.." || exit 1
for m in C B S; do
  python3 -m thesis.ch18.tune $m > thesis/ch18/tuning/${m}_stdout.txt 2>&1
done
