#!/bin/bash
# Set up a rig Mac for the camera rig, from checkouts side by side:
#
#   <dir>/orca_core              the rig's code, any branch (this script's checkout; with --pi, the
#                                commit the Pi deployed)
#   <dir>/orca_ui                any branch with ./dev (the environment is made in it)
#   <dir>/orca_firmware          wip/fw4-assembler (or a main with FW 4)   (optional: board writes)
#   <dir>/orcahand_description   main   (optional: without it, the hand model orca_core ships, as on
#                                the Pi; it ships a pinned copy, visual_calibration/hand_description)
#
#   experiments/visual_calibration/setup_rig.sh [--pi USER@HOST [--ssh "ssh -o ..."]]
#                                               [--no-firmware] [--no-weights] [--update]
#
# Other places: ORCA_UI, ORCA_FIRMWARE_REPO, ORCAHAND_DESCRIPTION (orca_core is always the
# checkout holding this script). Safe to run again: every step only does what is missing.
#
# 1. checks the checkouts: orca_core and orca_ui must be there, on any branch (the rig runs whatever
#    commit was deployed, whatever its branch is called). --pi (a Mac solving for a Pi rig): orca_core
#    must also be clean and at the commit the Pi deployed (ORCA_RIG_CODE in the Pi's ~/rig/DEPLOYED,
#    read over SSH, --ssh for the command), as the solve worker will require; else it stops before
#    anything changes. orca_firmware or orcahand_description on another branch is a warning, and
#    ORCAHAND_DESCRIPTION set to a folder without the hand model (v2/models/urdf) stops it;
# 2. orca_ui's environment on Python 3.12 (uv sync), orca_core's `rig` extra installed into it,
#    and orca_ui pointed at this orca_core (./dev local);
# 3. the BiRefNet weights (pinned revision) downloaded once (~450 MB) and run on a blank photo
#    (--no-weights skips it);
# 4. orca_firmware's ./setup.sh, its toolchain, unless it is there already (--update runs it
#    anyway, --no-firmware never);
# 5. node/npx and uvcc, Rosetta on an arm64 Mac;
# 6. the doctor (python -m visual_calibration.doctor). Its hardware checks fail until the rig's
#    cameras and boards are plugged in.
#
# Offline, a run again only warns where it could not refresh something it already has.
#
# Then start the console with experiments/visual_calibration/rig-console.sh, or, for a Pi rig, the
# solve worker (orca-rig-worker --pi USER@HOST): the last lines print the command.
set -eu
set -o pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
CORE=$(cd "$HERE/../.." && pwd)
ROOT=$(dirname "$CORE")
UI=${ORCA_UI:-$ROOT/orca_ui}
FIRMWARE=${ORCA_FIRMWARE_REPO:-$ROOT/orca_firmware}
DESCRIPTION_SET=${ORCAHAND_DESCRIPTION:+1}
DESCRIPTION=${ORCAHAND_DESCRIPTION:-$ROOT/orcahand_description}
case "$DESCRIPTION" in /*) ;; *) DESCRIPTION=$(pwd)/$DESCRIPTION ;; esac   # relative: from the caller's folder, as rig-console.sh
PYTHON_VERSION=3.12
UVCC=${ORCA_UVCC:-npx --yes --prefer-offline uvcc@8.0.0}

FIRMWARE_SETUP=1
FIRMWARE_UPDATE=0
WEIGHTS=1
PI=
SSH=ssh
while [ $# -gt 0 ]; do
    case "$1" in
        --no-firmware) FIRMWARE_SETUP=0 ;;
        --no-weights) WEIGHTS=0 ;;
        --update) FIRMWARE_UPDATE=1 ;;
        --pi | --ssh)
            case "${2:-}" in "" | -*) echo "setup_rig: $1 needs a value" >&2; exit 2 ;; esac
            if [ "$1" = --pi ]; then PI=$2; else SSH=$2; fi
            shift ;;
        -h | --help) sed -n '2,/^set -eu/s/^# \{0,1\}//p' "$0"; exit 0 ;;
        *) echo "setup_rig: unknown option $1 (--pi, --ssh, --no-firmware, --no-weights, --update, --help)" >&2; exit 2 ;;
    esac
    shift
done

WARNINGS=0
q() { printf '%q' "$1"; }
step() { printf '\n\033[1m== %s\033[0m\n' "$1"; }
ok() { printf '  ok    %s\n' "$1"; }
warn() { printf '  WARN  %s\n' "$1"; WARNINGS=$((WARNINGS + 1)); }
die() { printf '  ERROR %s\n' "$1" >&2; exit 1; }

step "Tools"
[ "$(uname -s)" = Darwin ] || warn "not macOS: the rig's camera code (ioreg, AVFoundation) is macOS only"
command -v git >/dev/null 2>&1 || die "git not found: xcode-select --install"
command -v uv >/dev/null 2>&1 || die "uv not found: curl -LsSf https://astral.sh/uv/install.sh | sh   (or: brew install uv)"
ok "git $(git --version | awk '{print $3}'), uv $(uv --version | awk '{print $2}')"

step "Checkouts"
branch_of() { git -C "$1" branch --show-current 2>/dev/null || true; }
check_checkout() {   # name dir branch required|optional [another branch taken]; a wrong branch: required stops, optional warns
    if [ ! -d "$2/.git" ] && [ ! -f "$2/.git" ]; then
        if [ "$4" = required ]; then
            die "$1: no git checkout at $(q "$2") (clone it there, or set its path: see --help)"
        fi
        warn "$1: no git checkout at $(q "$2")"
        return 1
    fi
    b=$(branch_of "$2")
    if [ "$b" = "$3" ] || { [ -n "${5:-}" ] && [ "$b" = "$5" ]; }; then
        ok "$1 at $(q "$2") ($b)"
    elif [ "$4" = required ]; then
        die "$1 at $(q "$2") is on '${b:-a detached HEAD}', not $3; nothing was changed. Switch it, then run this again:   git -C $(q "$2") switch $3"
    else
        warn "$1 at $(q "$2") is on '${b:-a detached HEAD}', not $3:   git -C $(q "$2") switch $3"
    fi
}
head_of() { git -C "$1" rev-parse --verify -q HEAD 2>/dev/null || true; }
check_rig_checkout() {   # name dir: there, on any branch
    [ -d "$2/.git" ] || [ -f "$2/.git" ] || die "$1: no git checkout at $(q "$2") (clone it there, or set its path: see --help)"
    b=$(branch_of "$2")
    h=$(head_of "$2")
    h=${h:0:7}
    ok "$1 at $(q "$2") (${b:-a detached HEAD}, ${h:-no commit})"
}
check_rig_checkout orca_core "$CORE"
check_rig_checkout orca_ui "$UI"
[ -f "$UI/dev" ] || die "orca_ui at $(q "$UI") has no ./dev script: not an orca_ui for the rig?"
core_dirty=$(git -C "$CORE" status --porcelain --untracked-files=no 2>/dev/null || true)
if [ -n "$PI" ]; then    # the solve worker refuses any other commit, and local changes (deploy.sh's -dirty)
    deployed=$($SSH -o BatchMode=yes -o ConnectTimeout=10 "$PI" 'cat ~/rig/DEPLOYED' 2>/dev/null) \
        || die "could not read ~/rig/DEPLOYED on $PI ($SSH $PI): check the SSH access without a password, the user (orca@...) or --ssh; nothing was changed"
    code=$(printf '%s\n' "$deployed" | sed -n 's/^ORCA_RIG_CODE=//p' | tail -n 1 | tr -d '[:space:]')
    head=$(head_of "$CORE")
    [ -n "$code" ] || die "$PI's ~/rig/DEPLOYED names no ORCA_RIG_CODE: deploy the rig's code there first (pi/deploy.sh); nothing was changed"
    case "$code" in *dirty*) die "$PI runs code deployed with local changes ($code): no Mac can match it; deploy a clean commit (pi/deploy.sh); nothing was changed";; esac
    [ -z "$core_dirty" ] || die "orca_core at $(q "$CORE") has local changes; the worker solves only from a clean checkout at the Pi's commit. Nothing was changed:   git -C $(q "$CORE") status"
    case "$head" in
        "$code"*) ok "orca_core is at the commit $PI deployed (${code:0:12})" ;;
        *) die "orca_core at $(q "$CORE") is at ${head:-no commit}, $PI runs $code; nothing was changed:   git -C $(q "$CORE") fetch && git -C $(q "$CORE") switch --detach ${code}" ;;
    esac
elif [ -n "$core_dirty" ]; then
    warn "orca_core at $(q "$CORE") has local changes: a solve worker refuses them (--pi checks against the Pi)"
fi
HAVE_DESCRIPTION=1
if [ -n "$DESCRIPTION_SET" ] && [ ! -d "$DESCRIPTION/v2/models/urdf" ]; then   # as rig-console.sh
    die "ORCAHAND_DESCRIPTION=$(q "$DESCRIPTION") is no orcahand_description checkout (no v2/models/urdf): fix the path, or unset it to use the hand model orca_core ships"
elif [ -d "$DESCRIPTION/.git" ] || [ -f "$DESCRIPTION/.git" ]; then
    check_checkout orcahand_description "$DESCRIPTION" main optional
elif [ -n "$DESCRIPTION_SET" ]; then
    ok "orcahand_description at $(q "$DESCRIPTION") (ORCAHAND_DESCRIPTION; not a git checkout)"
else
    HAVE_DESCRIPTION=0
    ok "hand model: the copy orca_core ships ($(q "$HERE/visual_calibration/hand_description"); no orcahand_description checkout needed)"
fi
HAVE_FIRMWARE=1
check_checkout orca_firmware "$FIRMWARE" wip/fw4-assembler optional main || HAVE_FIRMWARE=0   # main once FW 4 is on it
if [ "$HAVE_FIRMWARE" = 1 ] && [ ! -f "$FIRMWARE/tools/bench/cal_store.py" ]; then   # e.g. a main before FW 4
    warn "orca_firmware at $(q "$FIRMWARE") has no tools/bench/cal_store.py (no FW 4 yet): \"Write to board\" stays hidden:   git -C $(q "$FIRMWARE") switch wip/fw4-assembler"
fi

PY=$UI/.venv/bin/python
doctor() { (cd "$HERE" && "$PY" -m visual_calibration.doctor "$@"); }
packages_ok() { doctor opencv segmenter_packages rig_packages >/dev/null 2>&1; }
core_here() {   # orca_ui's Python imports this orca_core (asked from orca_ui's folder, as orca-ui runs)
    [ "$(cd "$UI" && "$PY" -c 'import os, orca_core; print(os.path.dirname(os.path.realpath(orca_core.__file__)))' 2>/dev/null)" \
        = "$(cd "$CORE/orca_core" && pwd -P)" ]
}

step "orca_ui's environment (Python $PYTHON_VERSION) with orca_core's rig extra"
if ! (cd "$UI" && uv sync --inexact --python "$PYTHON_VERSION" --quiet); then
    [ -x "$PY" ] || die "uv sync in $(q "$UI") failed (see above)"
    warn "uv sync in $(q "$UI") failed (offline?): keeping the environment it has"
fi
have=$("$PY" -c 'import sys; print("%d.%d" % sys.version_info[:2])')
[ "$have" = "$PYTHON_VERSION" ] || die "$(q "$PY") is Python $have, not $PYTHON_VERSION: rm -rf $(q "$UI/.venv") and run this again"
ok "$(q "$PY") (Python $have)"
if uv pip install --quiet --python "$PY" -r "$CORE/pyproject.toml" --extra rig; then
    ok "orca_core's rig extra installed (OpenCV, torch, transformers, ...)"
elif packages_ok; then
    warn "could not refresh orca_core's rig extra (offline?): the installed packages import"
else
    die "installing orca_core's rig extra failed (see above)"
fi
if ! (cd "$UI" && ./dev local "$CORE" >/dev/null); then
    core_here || die "./dev local $(q "$CORE") failed in $(q "$UI") (see above)"
    warn "./dev local failed (offline?): orca_ui already runs on this orca_core"
fi
core_here || die "orca_ui's Python does not import orca_core from $(q "$CORE"): cd $(q "$UI") && ./dev local $(q "$CORE")"
ok "orca_ui runs on this orca_core ($(q "$CORE"))"

step "BiRefNet weights"
if [ "$WEIGHTS" = 1 ]; then
    offline=
    doctor birefnet_weights >/dev/null 2>&1 && offline=1       # cached: load it without the network
    (cd "$HERE" && HF_HUB_OFFLINE=${offline:-${HF_HUB_OFFLINE:-}} "$PY" -c '
import time
import numpy as np
from hand_study.segment import BiRefNet
t = time.time()
s = BiRefNet()
s.prob(np.zeros((64, 64, 3), np.uint8))
print("  ok    BiRefNet loads and runs on %s (%.0f s)" % (s.dev, time.time() - t))
' 2>&1 | grep -v -e "^Loading weights" -e "Redirects are currently not supported") || die "BiRefNet did not load (network? see above)"
else
    warn "skipped (--no-weights): the first hand run downloads them"
fi

step "Firmware toolchain"
if [ "$HAVE_FIRMWARE" = 0 ]; then
    warn "no orca_firmware checkout: \"Write to board\" stays hidden (optional)"
elif [ "$FIRMWARE_SETUP" = 0 ]; then
    warn "skipped (--no-firmware)"
elif [ -x "$FIRMWARE/.arduino/bin/arduino-cli" ] && [ "$FIRMWARE_UPDATE" = 0 ]; then
    ok "$(q "$FIRMWARE/.arduino") is there (--update runs its ./setup.sh again)"
else
    (cd "$FIRMWARE" && ./setup.sh) || die "orca_firmware's ./setup.sh failed (see above)"
    ok "$(q "$FIRMWARE/.arduino")"
fi

step "Node and uvcc (the camera controls)"
cached=$(echo "$UVCC" | sed 's/ --yes / --no-install /')
if ! command -v npx >/dev/null 2>&1; then
    warn "npx not found: brew install node   (or https://nodejs.org)"
elif v=$($cached --version 2>/dev/null | tail -n 1) || v=$($UVCC --version 2>/dev/null | tail -n 1); then
    ok "uvcc $v ($UVCC)"
else
    warn "$UVCC --version failed (network on its first run?)"
fi
if [ "$(uname -m)" = arm64 ]; then
    if arch -x86_64 /usr/bin/true 2>/dev/null; then
        ok "Rosetta"
    else
        warn "Rosetta missing (the firmware toolchain needs it): softwareupdate --install-rosetta --agree-to-license"
    fi
fi

step "Doctor"
export ORCA_VISUAL_CALIBRATION="$HERE" ORCA_UI="$UI"
if [ "$HAVE_DESCRIPTION" = 1 ]; then export ORCAHAND_DESCRIPTION="$DESCRIPTION"; else unset ORCAHAND_DESCRIPTION; fi
if [ "$HAVE_FIRMWARE" = 1 ]; then export ORCA_FIRMWARE_REPO="$FIRMWARE"; else unset ORCA_FIRMWARE_REPO; fi
if [ "$WEIGHTS" = 1 ]; then
    doctor software || die "the software checks above failed: fix them and run this again"
else
    doctor software --skip birefnet_weights || die "the software checks above failed: fix them and run this again"
    doctor birefnet_weights || true
fi
echo
echo "The rig's hardware (errors until the cameras and boards are plugged in):"
doctor hardware || true

step "Done"
echo "  $WARNINGS warning(s) above."
echo "  Cameras: cd $(q "$HERE") && $(q "$PY") -m visual_calibration.sweep --assign-cameras"
echo "  Console: $(q "$HERE/rig-console.sh")"
if [ -n "$PI" ]; then
    echo "  Worker for $PI: cd $(q "$HERE") && ORCA_PYTHON=$(q "$PY") ./orca-rig-worker --pi $(q "$PI")$([ "$SSH" = ssh ] || echo " --ssh '$SSH'")"
fi
