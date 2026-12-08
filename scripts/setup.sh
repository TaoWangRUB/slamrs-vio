#!/usr/bin/env bash
# From a fresh clone to a built binary. Idempotent: every step is skipped when already done.
#
#   scripts/setup.sh            # CPU lane
#   GPU=1 scripts/setup.sh      # + the CubeCL/wgpu frontend lane (Vulkan / Metal)
#   BUILD=0 scripts/setup.sh    # sources and patches only, no cargo build
#
# 1. the slam-rs core: the pinned commit of the upstream monorepo, fetched alone (depth 1,
#    no blobs up front) and checked out sparsely - only packages/slam-rs;
# 2. upstream's dependency patch (cubecl-common), prepared by upstream's own module;
# 3. this repo's dependency patch (cubecl-spirv, rust/patches/), which needs the crate in
#    the cargo registry first - `cargo fetch` on the upstream workspace puts it there;
# 4. cargo build --release in rust/.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO}"
export PATH="${HOME}/.cargo/bin:${PATH}"
SUB=third_party/rerun-examples
PKG="${SUB}/packages/slam-rs"
PYTHON="${PYTHON:-python3}"
fail() { echo "REFUSING: $*" >&2; exit 1; }

command -v cargo >/dev/null || fail "no cargo. curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal"

# --- 1. the core ---------------------------------------------------------------------------
SHA="$(git ls-tree HEAD "${SUB}" | awk '{print $3}')"
[[ -n "${SHA}" ]] || fail "${SUB} is not a submodule of this checkout"
if [[ "$(git -C "${SUB}" rev-parse HEAD 2>/dev/null || true)" != "${SHA}" || ! -f "${PKG}/Cargo.toml" ]]; then
  URL="$(git config -f .gitmodules "submodule.${SUB}.url")"
  git submodule init -q "${SUB}"
  if [[ ! -e "${SUB}/.git" ]]; then
    mkdir -p "${SUB}"
    git -C "${SUB}" init -q
    git -C "${SUB}" remote add origin "${URL}"
    git -C "${SUB}" config remote.origin.promisor true
    git -C "${SUB}" config remote.origin.partialclonefilter blob:none
    git -C "${SUB}" sparse-checkout set packages/slam-rs
  fi
  echo "fetching slam-rs core ${SHA:0:8} (one commit, packages/slam-rs only)"
  git -C "${SUB}" fetch -q --depth 1 --filter=blob:none origin "${SHA}"
  git -C "${SUB}" checkout -q --detach FETCH_HEAD
  git submodule absorbgitdirs "${SUB}" >/dev/null
fi
echo "slam-rs core: $(git -C "${SUB}" log -1 --format='%h %ad' --date=short)"

# --- 2. upstream's patched dependency --------------------------------------------------------
"${PYTHON}" -c 'import sys; assert sys.version_info >= (3, 10), sys.version' \
  || fail "${PYTHON} is older than 3.10 (upstream's patch preparation needs it); set PYTHON="
"${PYTHON}" - "${PKG}" <<'PY'
import importlib.util, sys
from pathlib import Path
pkg = Path(sys.argv[1]).resolve()
spec = importlib.util.spec_from_file_location("ppd", pkg / "slam_rs/apis/prepare_patched_deps.py")
m = importlib.util.module_from_spec(spec); sys.modules["ppd"] = m; spec.loader.exec_module(m)
m.main(m.Config(package_dir=pkg))
PY

# --- 3. this repo's patched dependency -------------------------------------------------------
if [[ ! -f rust/target/patch/cubecl-spirv-0.11.0-pre.3/.patched ]]; then
  ls -d "${HOME}"/.cargo/registry/src/*/cubecl-spirv-0.11.0-pre.3 >/dev/null 2>&1 \
    || cargo fetch --quiet --manifest-path "${PKG}/Cargo.toml"
  rust/prepare_patches.sh
fi

# --- 4. build ------------------------------------------------------------------------------
[[ "${BUILD:-1}" == 1 ]] || { echo "sources ready; build skipped (BUILD=0)"; exit 0; }
FEATURES=(); [[ "${GPU:-0}" == 1 ]] && FEATURES=(--features gpu-wgpu)
(cd rust && cargo build --release "${FEATURES[@]}")
echo "built rust/target/release/slamrs-lc gpu=${GPU:-0}"
rust/target/release/slamrs-lc version
