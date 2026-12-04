#!/bin/bash
# From the Mac: put the rig's code on the Pi (rsync over SSH, not GitHub), record what was deployed,
# and (re)build the Pi's venv. Touches no hardware and no rig data (ORCA_HOME is never written).
#
#   experiments/visual_calibration/pi/deploy.sh [--pi orca@orca-pi.local] [--ui DIR] [--firmware DIR]
#                                               [--ssh "ssh -i KEY"] [--no-install] [--force]
#
# On the Pi:
#   ~/rig/code/orca_core       this checkout's tracked files (orca_core + experiments/visual_calibration), --delete'd
#   ~/rig/code/orca_ui         the orca_ui checkout (default: the orca_ui-<same suffix> worktree beside)
#   ~/rig/code/orca_firmware/tools/bench   orca_firmware's board tools (Write to board: cal_store.py)
#   ~/rig/bin/orca-rig-console, rig-remote, ship-check
#   ~/rig/rig.env              installed once; an existing one is kept (its diff to this one shown)
#   ~/rig/DEPLOYED             the commits (ORCA_RIG_CODE: each run records it, the Mac's worker checks it)
# Refused while a hand run runs on the Pi (--force overrides). The console is not restarted: sudo
# systemctl restart orca-rig on the Pi afterwards (its unit is set up on the Pi, not by this repo); until then it
# runs the code it started with, while each new run's processes would load the new code.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
CORE=$(cd "$HERE/../../.." && pwd)
PI=orca@orca-pi.local
UI=$(dirname "$CORE")/$(basename "$CORE" | sed 's/^orca_core/orca_ui/')
FW=${ORCA_FIRMWARE_REPO:-$(dirname "$CORE")/orca_firmware}
SSH=ssh
INSTALL=1
FORCE=0
while [ $# -gt 0 ]; do
    case "$1" in
        --pi) PI=$2; shift 2;;
        --ui) UI=$2; shift 2;;
        --firmware) FW=$2; shift 2;;
        --ssh) SSH=$2; shift 2;;
        --no-install) INSTALL=0; shift;;
        --force) FORCE=1; shift;;
        *) echo "deploy.sh: unknown option $1" >&2; exit 2;;
    esac
done
[ -f "$UI/orca_ui/__init__.py" ] || { echo "deploy.sh: no orca_ui checkout at $UI (--ui DIR)" >&2; exit 1; }
[ -f "$FW/tools/bench/cal_store.py" ] || { echo "deploy.sh: no orca_firmware tools at $FW (--firmware DIR)" >&2; exit 1; }
[ -f "$FW/oh_board/2_firmware/provision.py" ] || { echo "deploy.sh: $FW has no oh_board/2_firmware/provision.py (the bench tools import it)" >&2; exit 1; }
[ -f "$UI/orca_ui/webui/index.html" ] || { echo "deploy.sh: $UI has no built webui" >&2; exit 1; }
git -C "$CORE" rev-parse --git-dir >/dev/null 2>&1 || { echo "deploy.sh: $CORE is not a git checkout" >&2; exit 1; }

commit() { git -C "$1" rev-parse HEAD 2>/dev/null || echo unknown; }
dirty() { [ -n "$(git -C "$1" status --porcelain --untracked-files=no 2>/dev/null)" ] && echo "-dirty" || true; }
CC="$(commit "$CORE")$(dirty "$CORE")"
UC="$(commit "$UI")$(dirty "$UI")"
case "$CC$UC" in *dirty*) echo "deploy.sh: WARNING uncommitted changes: the Pi's runs will say -dirty and a Mac worker refuses them (--any-code)" >&2;; esac

# Never under a running hand run: its night imports code as it goes (a mix of two versions).
if [ "$FORCE" = 0 ] && $SSH "$PI" 'pgrep -f "[h]and_study.(run_hand|night)" >/dev/null'; then
    echo "deploy.sh: a hand run is running on the Pi: wait for it to end (or stop it), or --force" >&2
    exit 1
fi
EX=(--exclude .git --exclude .venv --exclude __pycache__ --exclude '*.pyc' --exclude .pytest_cache
    --exclude node_modules --exclude .DS_Store --exclude 'frontend/dist')
R=(rsync -a --delete -e "$SSH")
# orca_core goes over as its tracked files only (uncommitted changes to them included, and -dirty says so):
# an untracked or ignored file here would be imported on the Pi under a clean ORCA_RIG_CODE.
STAGE=$(mktemp -d "${TMPDIR:-/tmp}/orca-deploy.XXXXXX")
trap 'rm -rf "$STAGE"' EXIT
chmod 755 "$STAGE"
(cd "$CORE" && git ls-files -z | while IFS= read -r -d '' f; do
    if [ -e "$f" ] || [ -L "$f" ]; then printf '%s\0' "$f"; fi
done | COPYFILE_DISABLE=1 tar --null -T - -cf -) | tar -xf - -C "$STAGE"
[ -f "$STAGE/experiments/visual_calibration/pi/deploy.sh" ] || { echo "deploy.sh: could not stage $CORE's files" >&2; exit 1; }
$SSH "$PI" 'mkdir -p ~/rig/code/orca_firmware/tools ~/rig/bin'
echo "orca_core   $CC  <- $CORE (tracked files)"
"${R[@]}" "${EX[@]}" "$STAGE/" "$PI:rig/code/orca_core/"
echo "orca_ui     $UC  <- $UI"
"${R[@]}" "${EX[@]}" "$UI/" "$PI:rig/code/orca_ui/"
echo "firmware    $(commit "$FW")$(dirty "$FW")  <- $FW/tools/bench"
"${R[@]}" "${EX[@]}" "$FW/tools/bench/" "$PI:rig/code/orca_firmware/tools/bench/"
# The bench tools import provision (tools/bench/common.py -> oh_board/2_firmware/provision.py, stdlib only):
# without it cal_store.py, and so Write to board and a store restore, fail on the Pi with ModuleNotFoundError.
$SSH "$PI" 'mkdir -p ~/rig/code/orca_firmware/oh_board/2_firmware'
rsync -a -e "$SSH" "$FW/oh_board/2_firmware/provision.py" "$PI:rig/code/orca_firmware/oh_board/2_firmware/"
rsync -a -e "$SSH" "$HERE/orca-rig-console" "$HERE/rig-remote" "$HERE/ship-check" "$PI:rig/bin/"
if $SSH "$PI" 'test -f ~/rig/rig.env'; then
    $SSH "$PI" 'cat ~/rig/rig.env' | diff - "$HERE/rig.env" >/dev/null || {
        echo "~/rig/rig.env kept; it differs from this checkout's pi/rig.env:"; $SSH "$PI" 'cat ~/rig/rig.env' | diff - "$HERE/rig.env" || true; }
else
    rsync -a -e "$SSH" "$HERE/rig.env" "$PI:rig/rig.env"
fi
printf 'ORCA_RIG_CODE=%s\nORCA_RIG_UI=%s\nORCA_RIG_FIRMWARE=%s\nDEPLOYED_AT=%s\nDEPLOYED_FROM=%s\n' \
    "$CC" "$UC" "$(commit "$FW")" "$(date +%Y-%m-%dT%H:%M:%S%z)" "$(hostname -s):$CORE" | $SSH "$PI" 'cat > ~/rig/DEPLOYED'
if [ "$INSTALL" = 1 ]; then
    $SSH "$PI" 'bash ~/rig/code/orca_core/experiments/visual_calibration/pi/install.sh'
fi
# After DEPLOYED and the venv: a failure here leaves the Pi's code and DEPLOYED in agreement (and a first
# deploy has a venv to run it with).
$SSH "$PI" '~/rig/venv/bin/python ~/rig/code/orca_firmware/tools/bench/cal_store.py --help >/dev/null' \
    || { echo "deploy.sh: the board writer (cal_store.py) does not run on the Pi" >&2; exit 1; }
$SSH "$PI" '~/rig/bin/orca-rig-console --check' || echo "(the preflight fails until ORCA_HOME exists and the port is free)"
echo "now restart the console on the Pi so it runs this code: sudo systemctl restart orca-rig"
