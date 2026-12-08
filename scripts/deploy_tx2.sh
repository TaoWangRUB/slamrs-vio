#!/usr/bin/env bash
# Build slamrs-lc for the TX2 and put what `live` needs on the board.
#
#   scripts/deploy_tx2.sh                          # to tx2-wlan:/media/nvidia/workspace/slamrs-vio
#   TX2=nvidia@192.168.55.1 scripts/deploy_tx2.sh  # over the USB link
#
# The board runs Ubuntu 18.04 (glibc 2.27) and building there takes most of an hour, so the
# binary is cross-compiled here against that glibc with cargo-zigbuild. Needs, once:
#   rustup target add aarch64-unknown-linux-gnu
#   pip install cargo-zigbuild ziglang          # any venv on PATH will do
# and scripts/setup.sh to have run (the pinned core and the dependency patches).
#
# On the board it leaves bin/slamrs-lc and config/slamrs/ under DEST, which is what
# BEV_Jetson's scripts/vio_rig.sh looks for (SLAMRS_VIO_DIR). Nothing else there is touched:
# datasets/ and out/ stay.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TX2="${TX2:-tx2-wlan}"
DEST="${DEST:-/media/nvidia/workspace/slamrs-vio}"
TARGET=aarch64-unknown-linux-gnu
export PATH="${HOME}/.cargo/bin:${PATH}"
refuse() { echo "REFUSING: $*" >&2; exit 1; }

command -v cargo-zigbuild >/dev/null || refuse "no cargo-zigbuild: pip install cargo-zigbuild ziglang"
rustup target list --installed | grep -qx "$TARGET" || refuse "rustup target add $TARGET"
[[ -f "$REPO/third_party/rerun-examples/packages/slam-rs/Cargo.toml" ]] \
  || refuse "no slam-rs core: run scripts/setup.sh first"

cd "$REPO/rust"
cargo zigbuild --release --target "$TARGET.2.27" --features gpu-wgpu
BIN="target/$TARGET/release/slamrs-lc"

# The link's C++ side builds on the board in seconds and proves itself there: its selftest
# compares the NEON halving, which only exists on the board, with the scalar one.
ssh "$TX2" "mkdir -p '$DEST/bin' '$DEST/config' '$DEST/out' '$DEST/link'"
rsync -a "$BIN" "$TX2:$DEST/bin/"
rsync -a --delete "$REPO/config/slamrs" "$TX2:$DEST/config/"
rsync -a --delete --exclude build "$REPO/link/cpp" "$TX2:$DEST/link/"
ssh "$TX2" "cd '$DEST' && bin/slamrs-lc version && make -s -C link/cpp test | tail -1"
echo "deployed to $TX2:$DEST"
