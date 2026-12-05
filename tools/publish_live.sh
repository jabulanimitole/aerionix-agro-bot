#!/usr/bin/env bash
# Publish the robot's current public link (or "offline") to the 'live' branch of the GitHub repo.
# The GitHub Pages site reads it, so judges always find the robot from one permanent address.
#   tools/publish_live.sh https://something.trycloudflare.com
#   tools/publish_live.sh offline
set -e
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REMOTE="$(git -C "$APP_DIR" remote get-url origin)"
TMP="$(mktemp -d)"
if [ "$1" = "offline" ] || [ -z "$1" ]; then STATUS=offline; URL=""
elif [ "$1" = "starting" ]; then STATUS=starting; URL=""
else STATUS=online; URL="$1"; fi
printf '{"status":"%s","url":"%s","updated":"%s"}\n' "$STATUS" "$URL" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$TMP/live.json"
cd "$TMP"
git init -q
git checkout -q -b live
git add live.json
git -c user.name="Aerionix Agro-Bot" -c user.email="bot@aerionix.local" commit -q -m "Robot is $STATUS"
GIT_TERMINAL_PROMPT=0 timeout 30 git push -q -f "$REMOTE" live:live && echo "Published: robot $STATUS ${URL}"
rm -rf "$TMP"
