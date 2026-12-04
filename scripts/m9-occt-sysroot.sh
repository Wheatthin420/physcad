#!/usr/bin/env bash
# M9 rung 1: root-free OCCT sysroot + compile/link of the OCCT probe.
#
# Recipe (proven pattern from ~/pitbull-rs/scripts/lab/local_build_deps.sh):
#   apt-get download <pkgs>  ->  dpkg -x into a user-local sysroot  ->
#   fix/synthesize pkg-config data -> link against the extracted libs.
# No root, no dpkg db touched, nothing outside .spike/ (gitignored).
#
# Honest deviation from the plan, recorded: Ubuntu's libocct-*-dev 7.6.3
# debs ship NO .pc files (only /usr/lib/.../cmake/opencascade configs). So
# "fix pkg-config" becomes "synthesize occt.pc". The dev deb's libTK*.so ->
# libTK*.so.7 links need the runtime package's libTK*.so.7.6.3 (and a
# .so.7 -> .so.7.6.3 link, which Ubuntu omits) — created here.
#
# Usage:
#   scripts/m9-occt-sysroot.sh            # build sysroot + standalone probe
#   OCCT_SYSROOT=/path scripts/m9-occt-sysroot.sh
set -uo pipefail

WORK=$(cd "$(dirname "$0")/.." && pwd)
SYS=${OCCT_SYSROOT:-$WORK/.spike/occt-sysroot}
DEBS=$SYS/debs
TRIP=x86_64-linux-gnu
PROBE_SRC=$WORK/crates/kernel-spike/occt_probe
ART=$SYS/out
say() { printf 'm9-occt-sysroot: %s\n' "$*"; }

PKGS=(
  libocct-foundation-7.6t64 libocct-foundation-dev
  libocct-modeling-data-7.6t64 libocct-modeling-data-dev
  libocct-modeling-algorithms-7.6t64 libocct-modeling-algorithms-dev
  libocct-data-exchange-7.6t64 libocct-data-exchange-dev
  libocct-ocaf-7.6t64 libocct-ocaf-dev
  libocct-visualization-7.6t64 libocct-visualization-dev
  libtbb12 libtbbmalloc2 libfreetype6 libfreeimage3
  # freeimage's own runtime chain (TKXCAF -> TKV3d -> TKService -> freeimage;
  # hidden cost of the data-exchange stack, measured 2026-12-04):
  libjxr0t64 libimath-3-1-29t64 libopenexr-3-1-30
)

mkdir -p "$DEBS" "$ART"
cd "$DEBS" || exit 1

# 1. Fetch the debs (apt-cache candidate must be 7.6.3+dfsg1-7.1build1 here).
need=()
for p in "${PKGS[@]}"; do
  ls "${p}_"*.deb >/dev/null 2>&1 || need+=("$p")
done
if ((${#need[@]})); then
  say "apt-get download: ${need[*]}"
  apt-get download "${need[@]}" || { say "DOWNLOAD FAILED"; exit 1; }
fi

# 2. Extract every deb into the sysroot (overlays; dpkg -x needs no root).
for d in *.deb; do
  say "dpkg -x $d"
  dpkg -x "$d" "$SYS" || { say "EXTRACT FAILED: $d"; exit 1; }
done
rm -f "$SYS/$TRIP-missing-marker" 2>/dev/null || true

LIBDIR=$SYS/usr/lib/$TRIP
say "soname symlinks"
shopt -s nullglob
for so in "$LIBDIR"/libTK*.so.7.6.3; do
  base=${so##*/}                       # libTKernel.so.7.6.3
  maj=${base%.7.6.3}.7                 # libTKernel.so.7
  [ -e "$LIBDIR/$maj" ] || ln -s "$base" "$LIBDIR/$maj"
done
# tbb: runtime pkg ships libtbb.so.12 / libtbbmalloc.so.2 only; add dev links.
[ -e "$LIBDIR/libtbb.so.12" ]     && [ ! -e "$LIBDIR/libtbb.so" ]     && ln -s libtbb.so.12 "$LIBDIR/libtbb.so"
[ -e "$LIBDIR/libtbbmalloc.so.2" ] && [ ! -e "$LIBDIR/libtbbmalloc.so" ] && ln -s libtbbmalloc.so.2 "$LIBDIR/libtbbmalloc.so"

# 3. Synthesize pkg-config data (Ubuntu ships none).
PCDIR=$LIBDIR/pkgconfig
mkdir -p "$PCDIR"
LIBS=""
for so in "$LIBDIR"/libTK*.so; do
  name=${so##*/}; name=${name#lib}; name=${name%.so}
  LIBS="$LIBS -l$name"
done
cat > "$PCDIR/occt.pc" <<EOF
prefix=$SYS/usr
libdir=\${prefix}/lib/$TRIP
includedir=\${prefix}/include/opencascade

Name: OpenCascade (user-local OCCT $SYS sysroot)
Description: synthesized for root-free builds (Ubuntu debs ship no .pc)
Version: 7.6.3
Cflags: -I\${includedir}
Libs: -L\${libdir} -Wl,--as-needed $LIBS -ltbb
EOF
say "wrote $PCDIR/occt.pc"
export PKG_CONFIG_PATH=$PCDIR
say "pkg-config check: $(pkg-config --modversion occt 2>&1)"

# 4. Compile the shim + link the STANDALONE probe (occt_probe/probe.rs).
#    Binding choice: hand-written extern-C shim against the debs' headers,
#    NOT crates.io occt-sys — occt-sys builds OCCT from source (hours); the
#    debs give prebuilt 7.6.3 .so's and the shim is already written. The
#    same shim.o feeds the cargo-test rungs via crates/kernel-spike/build.rs.
INC=$SYS/usr/include/opencascade
say "g++ -c shim.cpp (C++17)"
g++ -std=c++17 -O1 -fPIC -I"$INC" -c "$PROBE_SRC/shim.cpp" -o "$ART/shim.o" || { say "SHIM COMPILE FAILED"; exit 1; }

say "link probe (rustc drives; sysroot libs via -l dylib=)"
LINK_FLAGS=""
for so in "$LIBDIR"/libTK*.so; do
  name=${so##*/}; name=${name#lib}; name=${name%.so}
  LINK_FLAGS="$LINK_FLAGS -l dylib=$name"
done
ar rcs "$ART/libocct_shim_m9.a" "$ART/shim.o"
rustc -O -g "$PROBE_SRC/probe.rs" -o "$ART/occt_probe" \
  -L "$ART" -l static=occt_shim_m9 \
  -L "$LIBDIR" $LINK_FLAGS -l dylib=tbb -l dylib=stdc++ \
  -C "link-arg=-Wl,-rpath,$LIBDIR" -C "link-arg=-Wl,--disable-new-dtags" \
  || { say "LINK FAILED"; exit 1; }
say "BUILT $ART/occt_probe"

# 5. Cost report.
say "sysroot size: $(du -sh "$SYS" | cut -f1)"
say "probe binary: $(stat -c %s "$ART/occt_probe") bytes"
say "runtime .so deps from sysroot (RPATH):"
ldd "$ART/occt_probe" | grep -E "TK|tbb" | sed 's/^/    /' | head -30
