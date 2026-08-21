#!/usr/bin/env bash
# check-comment-length.sh - flag /* ... */ block comments longer than
# MAX_LINES physical lines (default 2, matching this project's convention:
# comments are 1 line preferred, 2 if necessary, with detail pushed
# elsewhere rather than repeated inline).
#
# Emits one line per offending block in the format
#   <path>:<line>:<col>:<severity>:<message>:<code>
# which trunk parses via parse_regex. Always exits 0; findings go to stdout.
#
# Usage: check-comment-length.sh <file> [<file> ...]

set -euo pipefail

MAX_LINES="${MAX_LINES:-2}"

awk -v max="${MAX_LINES}" '
  /\/\*/ {
    if ($0 ~ /\*\//) {
      next
    }
    start = FNR
    n = 1
    next
  }
  n > 0 {
    n++
    if ($0 ~ /\*\//) {
      if (n > max) {
        printf "%s:%d:1:warning:comment block spans %d lines (limit %d) -- trim to the essential why, point at the plan doc for detail:comment-too-long\n", \
          FILENAME, start, n, max
      }
      n = 0
    }
  }
' "$@"
