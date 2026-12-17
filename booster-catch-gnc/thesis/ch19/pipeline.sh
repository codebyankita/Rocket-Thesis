#!/bin/sh
# Remaining compute for Chapters 18 and 19, in order. Every step resumes from its logs,
# so after a machine restart just run this script again.
cd "$(dirname "$0")/../.." || exit 1
L=thesis/ch19/runs; mkdir -p $L
while pgrep -f "^python3 -m thesis.ch18.tune S" > /dev/null; do sleep 30; done
[ -f thesis/ch18/tuning/S_selected.json ] || python3 -m thesis.ch18.tune S >> thesis/ch18/tuning/S_stdout.txt 2>&1
[ -f thesis/ch18/figures/out/ch18_lessons.json ] || python3 -m thesis.ch18.figures.lessons > $L/lessons_stdout.txt 2>&1
python3 -m thesis.ch19.campaign main >> $L/main_stdout.txt 2>&1
python3 -m thesis.ch19.campaign secondary >> $L/secondary_stdout.txt 2>&1
echo done > $L/PIPELINE_DONE
