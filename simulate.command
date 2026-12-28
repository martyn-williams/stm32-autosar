#!/bin/bash
set -eu
cd "$(dirname "$0")"
renode=${RENODE:-../apps/Renode.app/Contents/MacOS/renode}
if [ ! -x "$renode" ]; then renode=${RENODE:-renode}; fi
exec "$renode" --disable-xwt --console sim.resc
