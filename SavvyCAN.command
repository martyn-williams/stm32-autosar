#!/bin/bash
cd "$(dirname "$0")"
export XDG_CONFIG_HOME="$PWD/profile"
profile="$XDG_CONFIG_HOME/evtv.me/SavvyCAN.ini"
mkdir -p "$(dirname "$profile")"
if [ ! -e "$profile" ]; then cp config/SavvyCAN.ini "$profile"; fi
exec "${SAVVYCAN:-../apps/SavvyCAN.app/Contents/MacOS/SavvyCAN}"
