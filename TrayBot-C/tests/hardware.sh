#!/usr/bin/env bash
# Check implicit and explicit chassis selection and per-axis continuous ratings.
set -euo pipefail
exe=$1
mkdir -p run
root=$(mktemp -d run/check-hardware-XXXXXX)
trap 'rm -r -- "$root"' EXIT
function test_configuration() {
    local name=$1
    shift
    "$exe" check "$@" --out "$root/$name"
}
function reject_configuration() {
    local rc=0
    "$exe" check "$@" --out "$root/bad" || rc=$?
    test "$rc" = 2
    test ! -e "$root/bad"
}
test_configuration default
test_configuration d250 --hardware d250
test_configuration base --hardware base
cmp "$root/default/model.xml" "$root/d250/model.xml"
grep -q '"hardware": "d250"' "$root/default/manifest.json"
test "$(grep -c 'ctrlrange="-4 4"' "$root/base/model.xml")" = 4
for nm in 6 7 8; do
    test_configuration "n$nm" --wheel-nm "$nm"
    test "$(grep -c "ctrlrange=\"-$nm $nm\"" "$root/n$nm/model.xml")" = 2
    test "$(grep -c 'ctrlrange="-4 4"' "$root/n$nm/model.xml")" = 2
done
cmp "$root/default/model.xml" "$root/n8/model.xml"
reject_configuration --hardware d280 --wheel-nm 7
reject_configuration --wheel-nm 6 --hardware base
reject_configuration --wheel-nm 9
reject_configuration --hardware base --hardware d250
reject_configuration --wheel-nm 6 --wheel-nm 7

# Inspect the full batch plan without running the multi-gigabyte sweep.
for hardware in "" base; do
    model=${hardware:-d250}
    plan="$root/plan-$model"
    HARDWARE="$hardware" MPC=mpc21 BIN=/bin/true bash tools/mpc-acceptance.sh "$plan"
    awk -v model="$model" '
        $2 == "replay" { if (/--hardware/) exit 1; replay++; next }
        {
            count = 0
            for (i=1; i<=NF; ++i) if ($i == "--hardware") {
                if ($(i+1) != model) exit 1
                count++
            }
            if (count != 1) exit 1
            run++
        }
        END { if (!run || !replay) exit 1 }
    ' "$plan/logs/commands.sh"
done
