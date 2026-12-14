#!/usr/bin/env bash
# Headless checks for inflatables/core (no Rhino).
# bash inflatables/check/run.sh [all|maths|flat|pattern|inflate] [outDir]   (default outDir: inflatables/check/out, git-ignored)
set -e
here="$(cd "$(dirname "$0")" && pwd)"
dotnet build -c Release -nologo -v q "$here/check.csproj"
"$here/bin/Release/net48/check.exe" "${1:-all}" "${2:-$here/out}" "${@:3}"
