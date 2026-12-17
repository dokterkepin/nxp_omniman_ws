#!/usr/bin/env bash
# Runs a script; after Ctrl+C or exit, press Enter to run it again.
# Close the window (or Ctrl+D) to quit.   usage: loop.sh <script> [args]
trap ':' INT   # Ctrl+C stops the script, not this loop
while true; do
  bash "$@"
  echo
  read -rp "Stopped. Press Enter to start again, Ctrl+D or close the window to quit. " || exit 0
  clear
done
