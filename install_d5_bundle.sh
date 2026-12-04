#!/usr/bin/env bash
# install_d5_bundle.sh — copy a D5 diffusion bundle into the default policy store.
#
# Usage (host or container; both see the same checkout):
#   ./install_d5_bundle.sh <source-bundle-dir> [--name <policy-name>]
#
# The bundle directory must contain descriptor.json plus the asset files it declares.
# The policy name defaults to the source directory's basename.
# After install, the bundle appears in:
#   ./start_controller.sh --list-policies
# and can be activated with:
#   ./start_controller.sh --simulation --tracking-policy <policy-name>
#
# The default store is git-ignored, so the installed bundle is never committed.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STORE="$SCRIPT_DIR/x2_controller/x2_rl_deploy_controller/config/rl_model"

die()  { echo "error: $*" >&2; exit 1; }
info() { echo "  $*"; }

SRC=""
NAME=""
while [ $# -gt 0 ]; do
  case "$1" in
    --name) NAME="${2:?--name needs a value}"; shift 2 ;;
    -*) die "unknown option '$1'" ;;
    *) [ -z "$SRC" ] || die "only one source directory is allowed"; SRC="$1"; shift ;;
  esac
done

[ -n "$SRC" ] || die "usage: $0 <source-bundle-dir> [--name <policy-name>]"
SRC="$(realpath -e -- "$SRC")" || die "source not found: $SRC"
[ -d "$SRC" ] || die "source must be a directory: $SRC"
[ -f "$SRC/descriptor.json" ] || die "no descriptor.json in $SRC (not a D5 bundle)"

[ -n "$NAME" ] || NAME="$(basename "$SRC")"
# Validate: name must match [A-Za-z0-9][A-Za-z0-9._-]* (same check as the controller)
if ! printf '%s' "$NAME" | grep -qE '^[A-Za-z0-9][A-Za-z0-9._-]*$'; then
  die "policy name must match [A-Za-z0-9][A-Za-z0-9._-]* (got: $NAME)"
fi
# Refuse collision with an existing .onnx or .yaml of the same name
[ ! -f "$STORE/$NAME.onnx" ] || die "a PPO policy '$NAME.onnx' already exists in the store — choose a different name"
[ ! -f "$STORE/$NAME.yaml" ] || die "a VAE policy '$NAME.yaml' already exists in the store — choose a different name"

DEST="$STORE/$NAME"
if [ -d "$DEST" ]; then
  info "replacing existing bundle at $DEST"
  rm -rf "$DEST"
fi

cp -a "$SRC" "$DEST"
info "installed: $DEST"
info "descriptor: $DEST/descriptor.json"
info ""
info "To list all policies (including this bundle):"
info "  ./start_controller.sh --list-policies"
info ""
info "To start the controller with this bundle:"
info "  ./start_controller.sh --simulation --tracking-policy $NAME"
