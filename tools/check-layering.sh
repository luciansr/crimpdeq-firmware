#!/usr/bin/env bash
# Check that the controller/application boundary has not rotted.
#
# The boundary is already enforced by cargo — `crimpdeq-core` does not depend on
# a board crate, so it *cannot* name one. What cargo cannot catch is the binary
# quietly growing hardware code again, or `crimpdeq-core` picking up a HAL
# dependency in a future edit. This is the cheap backstop for both.
#
# Comments are stripped before matching, deliberately. The interesting prose in
# `crimpdeq-core` says things like "core gains no dependency on embassy", and a
# guard that forced that sentence to be deleted in order to pass would be making
# the documentation worse to satisfy a regex. What matters is the code.
set -euo pipefail

status=0

# Strip `//` line comments (including doc comments) and blank the result.
strip_comments() {
    sed -E 's://.*::' "$1"
}

check() {
    local label="$1" pattern="$2"
    shift 2
    local hits=""
    for file in "$@"; do
        [ -f "$file" ] || continue
        local found
        found=$(strip_comments "$file" | grep -nE "$pattern" | sed "s|^|${file}:|") || true
        [ -n "$found" ] && hits="${hits}${found}"$'\n'
    done
    if [ -n "$hits" ]; then
        echo "FAIL: $label"
        echo "$hits" | sed '/^$/d' | sed 's/^/    /'
        status=1
    else
        echo "ok: $label"
    fi
}

# The binary owns panic handlers, task shims and build-time choices. Naming a
# peripheral here means board code has leaked back out of the controller crate.
check "crates/firmware names no peripheral" \
    'embassy_nrf|trouble_host|nrf_sdc|nrf_mpsl|peripherals\.|\bP0_|\bP1_|saadc|Twim|Spim|pac::' \
    crates/firmware/src/*.rs

# The application is hardware-agnostic and host-tested. A HAL here would put an
# executor back in the middle of the logic, which is the thing this refactor
# removed.
check "crates/core names no HAL" \
    '\bembassy_[a-z]|\btrouble_host|\bdefmt\b|critical_section|\bnrf_' \
    crates/core/src/*.rs crates/core/src/*/*.rs

exit "$status"
