#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
mkdir -p vendor
checkout() {
    local dir="vendor/$1" url="https://github.com/$2.git" revision="$3"
    if [ ! -e "$dir" ]; then
        git init -q "$dir"
        git -C "$dir" remote add origin "$url"
        git -C "$dir" fetch --depth 1 origin "$revision"
        git -C "$dir" checkout -q --detach FETCH_HEAD
    fi
    if [ "$(git -C "$dir" rev-parse HEAD)" != "$revision" ]; then
        echo "Expected $dir at $revision. Check the local checkout." >&2
        exit 1
    fi
}
checkout autoas autoas/as e44a55f85b3ef798e1d2e900115cdddfeaf65dbe
patch_file="$PWD/scripts/autoas.patch"
if ! git -C vendor/autoas apply --reverse --check "$patch_file" 2>/dev/null; then
    git -C vendor/autoas apply "$patch_file"
fi
checkout freertos FreeRTOS/FreeRTOS-Kernel dbf70559b27d39c1fdb68dfb9a32140b6a6777a0
checkout lwip lwip-tcpip/lwip 77dcd25a72509eb83f72b033d219b1d40cd8eb95
checkout mbedtls Mbed-TLS/mbedtls 22098d41c6620ce07cf8a0134d37302355e1e5ef
checkout stm32-mcal nvdungx/STM32F4_MCAL 98a5a73269b137711bddde2237f79b6680d0a969
