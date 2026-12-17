#!/bin/zsh
# Isolated, headless replay. No printer device or cloud integration.
set -euo pipefail
code="${0:A:h}"
: "${OMNIS_SCRATCH:?Set OMNIS_SCRATCH to an external work directory}"
export OMNIS_SCRATCH="${OMNIS_SCRATCH:A}"
[[ "$OMNIS_SCRATCH" != "${code:h:h:h}"* ]] || exit 2
python="${PYTHON:-${code:h}/.venv/bin/python}"
[[ -x "$python" ]] || { print -u2 'Set PYTHON to the Python 3.15 executable'; exit 2; }
python="${python:a}"
export PYTHONPATH="$code:${code:h}" PYTHONDONTWRITEBYTECODE=1
root="$OMNIS_SCRATCH"
mkdir -p "$root"/{log,tmp}
export TMPDIR="$root/tmp"
cd "$root"
run() {
    print -r -- "$@"
    "$python" -u "$code/$1.py" "${@:2}" 2>&1 | tee "$root/log/$1.log"
}
mode=${1:-all}
case $mode in
 all|geometry|slice|checks|photos|controls|verify) ;;
 *) print -u2 'Use all, geometry, slice, checks, photos, controls or verify'; exit 2 ;;
esac
if [[ $mode == all || $mode == geometry ]]; then
    run make
fi
if [[ $mode == all || $mode == slice || $mode == controls ]]; then
    # Only the shipped BBL preset tree. Do not copy user accounts or printer profiles.
    sys='Library/Application Support/BambuStudio/system'
    presets="$HOME/$sys/BBL"
    mkdir -p "$root/home/$sys"
    [[ -d "$root/home/$sys/BBL" ]] || cp -R "$presets" "$root/home/$sys/BBL"
    export HOME="$root/home" CFFIXED_USER_HOME="$root/home"
    if [[ $mode == controls ]]; then run roof_controls; exit 0; fi
    run projects
    run metrics
    run bearing
fi
if [[ $mode == all || $mode == checks ]]; then
    for script in bounds profile_check mount drivers assembly_check contact access sizes wire pincheck bundles loom probe tolerance3 gauge support strength detailed endpoint offset press margins fingertip fall transfer service; do
        run "$script"
    done
    run actual coarse physical
fi
if [[ $mode == all || $mode == photos ]]; then
    run views compare motion cut lift service access
fi
if [[ $mode == all || $mode == verify ]]; then
    run test_shutter
fi
