#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
if [ ! -f config/GEN/PduR_Cfg.h ]; then
    echo "Generate the firmware configuration with generate.py before running Cppcheck." >&2
    exit 1
fi
python3 build.py --analysis-config
exec cppcheck --project=build/application-commands.json --platform=unix32 --std=c11 --enable=style \
    --addon="${MISRA_ADDON:-misra}" --relative-paths=. --error-exitcode=1 "$@"
