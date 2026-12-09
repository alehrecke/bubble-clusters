#!/usr/bin/env bash
# Compile networks/core against Rhino 8's DLLs and run the headless checks.
# Usage: bash networks/check/run.sh [outDir] [steps] [seed] [nPoints]   Physarum sim + extraction, PNG views
#        bash networks/check/run.sh steiner [seed] [nPoints]            Steiner Finder: closed-form cases + star/MST/Physarum-seed comparison
#        bash networks/check/run.sh tubes [outDir]                       Network Tubes: junction/topology checks + PNG views
# Env overrides for the Physarum run: SA RA SO POP FOOD DEP DECAY THR MINLOOP RELAX STRAIGHT CELL WALLS ZTOP
set -e
cd "$(dirname "$0")"
dotnet build -c Release -nologo -v q check.csproj
PATH="/c/Program Files/Rhino 8/System:$PATH" ./bin/Release/net48/check.exe "$@"
