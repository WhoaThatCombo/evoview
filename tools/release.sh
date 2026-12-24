#!/bin/bash
# tools/release.sh [out.exe] : the exe as it ships - optimised across crates,
# without the folders of the PC it was built on (cargo puts the source paths
# of every crate into the panic messages, the account's name with them), and a
# check that none is left. CARGO_TARGET_DIR and CARGO_BUILD_JOBS as usual.
cd "$(dirname "$0")/.." || exit 1
home=$(cygpath -w "${CARGO_HOME:-$HOME/.cargo}"); here=$(cygpath -w "$PWD"); rust=$(cygpath -w "$(rustc --print sysroot)")
sep=$'\x1f'
export CARGO_ENCODED_RUSTFLAGS="--remap-path-prefix=$home\\registry\\src=crates${sep}--remap-path-prefix=$here=evoview${sep}--remap-path-prefix=$rust=rust"
# (C and C++ sources of the crates: __FILE__)
for v in CFLAGS CXXFLAGS; do export $v="${!v} -ffile-prefix-map=$(cygpath -m "$home")=crates -ffile-prefix-map=${home//\\/\\\\}=crates"; done
cargo build --release || exit 1
exe="$(cygpath "${CARGO_TARGET_DIR:-target}")/release/evoview.exe"
me=$(cmd //c "echo %USERNAME%" | tr -d '\r')
left=$(strings -n 5 "$exe" | grep -ic "users[\\/]$me")
[ "$left" = 0 ] || { echo "$left path(s) with the account's name are left:"; strings -n 5 "$exe" | grep -i "users[\\/]$me" | cut -c1-120 | sort | uniq -c | sort -rn | head -5; exit 1; }
[ -n "$1" ] && cp "$exe" "$1"
ls -la "$exe"; md5sum "$exe"
