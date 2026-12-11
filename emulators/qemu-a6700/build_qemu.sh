#!/bin/sh
# Build qemu-system-aarch64 with the sony-a6700 machine (Debian packages: build-essential
# ninja-build pkg-config libglib2.0-dev libpixman-1-dev python3-venv flex bison zlib1g-dev libslirp-dev).
# usage: build_qemu.sh /path/to/qemu-<version> [PRIVATE_DIR]   (env PLUGIN_OUT overrides the plugin output dir)
# Supported trees (install_machine.sh selects the anchors by the tree's VERSION file):
#   10.0.0  current build; tarball SHA-256 22c075601fdcf8c7b2671a839ebdcef1d4f2973eb6735254fd2e1bd0f30b3896
#   11.1.4  port (E9430);  tarball SHA-256 2ec793f6eb71425797906837e05f7539df2ba580810d5bcfcbb06f2dc9b07458
#
# Without PRIVATE_DIR the machine sources are copied into the given tree and it is built in
# <tree>/build (the shared build every default QBIN points at).
#
# With PRIVATE_DIR (for example ~/qemu-a6700-build/<agent-id>) the given tree is only read:
# it is cloned once to PRIVATE_DIR/<tree name> (copy-on-write where the filesystem allows,
# its build/ directory left out), the machine sources are installed into the clone and the
# clone is built in its own build/. Parallel agents each use their own PRIVATE_DIR, so no
# two ninja runs share a build directory and no agent's machine sources overwrite another's.
# Run the result with QBIN=<printed path>.
#
# Environment:
#   A6700_LTO=1          opt-in link-time optimisation and -O3, built in <tree>/build-lto (its own
#                        configure; the normal build/ stays untouched). QBIN then points there.
#   A6700_BASE_TREE      canonical base tree for the F-060 core-file check (default: the first of
#                        $A6700_QEMU_BUILD|~/qemu-a6700-build / {q11.1.4/,}qemu-<VERSION of the built tree>
#                        that exists; the candidates are printed when none does); a difference is a warning.
#   A6700_LAYOUT_STRICT=1  fail the script when the built binary's snapshot layout drifted from a
#                        pinned rung (default: warning only; see tools.research.a6700_layout).
#                        A frozen bin (A6700_BIN_ID) also gets bins/<id>/machine-identity.json (P-004 E3:
#                        `a6700_layout record-bin`, the machine identity per pinned rung).
#   A6700_BIN_ID=<id>    freeze the built binary as <build root>/bins/<id>-<sha8>/qemu-system-aarch64
#                        (build root: A6700_QEMU_BUILD, default ~/qemu-a6700-build) with a tree.json
#                        manifest (F-113: source tree relative to the build root, emulators commit,
#                        plugin API version, qemu-plugin.h SHA-256); the plugins then go to
#                        <repo>/artifacts/a6700-boot/plugins/<id>-<sha8>/ unless PLUGIN_OUT is set.
set -e
SRC="$1"; PRIVATE="$2"; HERE="$(cd "$(dirname "$0")" && pwd)"
[ -n "$SRC" ] && [ -f "$SRC/hw/arm/virt.c" ] || {
  echo "usage: $0 /path/to/qemu-<version> [PRIVATE_DIR]" >&2
  # F-193: list the trees this host has (a pristine tree may sit under <build root>/q<ver>/).
  for t in "${A6700_QEMU_BUILD:-$HOME/qemu-a6700-build}"/qemu-* "${A6700_QEMU_BUILD:-$HOME/qemu-a6700-build}"/q*/qemu-*; do
    [ -f "$t/hw/arm/virt.c" ] && echo "  tree: $t" >&2
  done
  exit 2
}
if [ -n "$PRIVATE" ]; then
  DEST="$PRIVATE/$(basename "$(cd "$SRC" && pwd)")"
  if [ ! -f "$DEST/hw/arm/virt.c" ]; then
    mkdir -p "$DEST"
    for entry in "$SRC"/* "$SRC"/.[!.]*; do
      [ -e "$entry" ] || continue
      case "$(basename "$entry")" in build|build-*) continue ;; esac
      # APFS clone (macOS), then reflink (GNU cp), then a plain copy.
      cp -c -R "$entry" "$DEST/" 2>/dev/null \
        || cp -R --reflink=auto "$entry" "$DEST/" 2>/dev/null \
        || cp -R "$entry" "$DEST/"
    done
    echo "cloned $SRC -> $DEST (without build/)"
  fi
  SRC="$DEST"
fi
# A6700_NO_INSTALL=1 builds the tree's own machine sources (an older rung base, F-055): put the
# base commit's files into the tree (git show <commit>:<path>), and install_machine.sh is skipped.
if [ "$A6700_NO_INSTALL" = 1 ]; then
  [ -f "$SRC/hw/arm/sony-a6700.c" ] || { echo "A6700_NO_INSTALL=1 but $SRC has no machine sources" >&2; exit 2; }
  echo "A6700_NO_INSTALL=1: building the machine sources already in $SRC (install_machine.sh skipped)"
else
  sh "$HERE/install_machine.sh" "$SRC"
fi
# Build identity (struct-definition hashes, core tree hash) embedded in the layout descriptor.
python3 "$HERE/build_info.py" gen "$SRC"
# F-060: the core files must match the canonical base tree the pinned rungs were built from.
# F-193: the base tree is found here, not named in the rules file. Candidates (first with a VERSION
# file equal to the built tree's wins): A6700_BASE_TREE, then <build root>/{q<ver>/,}qemu-<ver>.
CANON=""; TREE_VER="$(cat "$SRC/VERSION")"; BROOT_C="${A6700_QEMU_BUILD:-$HOME/qemu-a6700-build}"
CANDS="${A6700_BASE_TREE:+$A6700_BASE_TREE }$BROOT_C/q$TREE_VER/qemu-$TREE_VER $BROOT_C/qemu-$TREE_VER"
for cand in $CANDS; do
  if [ -f "$cand/VERSION" ] && [ "$(cat "$cand/VERSION")" = "$TREE_VER" ]; then CANON="$cand"; break; fi
done
if [ -z "$CANON" ]; then
  echo "WARNING: no base tree found for the F-060 core-file check (VERSION $TREE_VER); looked at: $CANDS (set A6700_BASE_TREE)" >&2
elif [ "$(cd "$CANON" && pwd -P)" != "$(cd "$SRC" && pwd -P)" ]; then
  python3 "$HERE/build_info.py" core-diff "$SRC" "$CANON" || true
fi
BDIR=build; EXTRA_CONF=""
if [ "$A6700_LTO" = 1 ]; then
  BDIR=build-lto; EXTRA_CONF="--enable-lto --extra-cflags=-O3"
  echo "A6700_LTO=1: link-time optimisation and -O3 in $SRC/$BDIR"
fi
mkdir -p "$SRC/$BDIR" && cd "$SRC/$BDIR"
# shellcheck disable=SC2086
[ -f build.ninja ] || ../configure --target-list=aarch64-softmmu --disable-docs --disable-user --disable-tools --disable-guest-agent --disable-gtk --disable-sdl --disable-vnc --disable-opengl --disable-curses --disable-werror --disable-pvg $EXTRA_CONF
if command -v nproc >/dev/null 2>&1; then
  JOBS=$(nproc)
else
  JOBS=$(sysctl -n hw.ncpu)
fi
ninja -j"$JOBS" qemu-system-aarch64
sha256_of() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }
QBIN_OUT="$SRC/$BDIR/qemu-system-aarch64"
# F-113: freeze the binary under bins/ with a manifest naming the tree it came from.
BIN_TAG=""
if [ -n "$A6700_BIN_ID" ]; then
  BROOT="${A6700_QEMU_BUILD:-$HOME/qemu-a6700-build}"
  BIN_TAG="$A6700_BIN_ID-$(sha256_of "$QBIN_OUT" | cut -c1-8)"
  BIN_DIR="$BROOT/bins/$BIN_TAG"
  [ -e "$BIN_DIR" ] && { echo "build_qemu.sh: $BIN_DIR exists; frozen bins are never overwritten" >&2; exit 2; }
  mkdir -p "$BIN_DIR"
  cp "$QBIN_OUT" "$BIN_DIR/qemu-system-aarch64"
  python3 "$HERE/build_info.py" bin-manifest "$SRC" "$BROOT" "$HERE" > "$BIN_DIR/tree.json.tmp"
  mv -f "$BIN_DIR/tree.json.tmp" "$BIN_DIR/tree.json"
  QBIN_OUT="$BIN_DIR/qemu-system-aarch64"
  echo "BIN=$QBIN_OUT manifest=$BIN_DIR/tree.json"
fi
# Plugins: every tools/*.c is built by build_plugin.sh (the single plugin build entry point) against
# this tree's include/plugins/qemu-plugin.h into PLUGIN_OUT (default
# <repo>/artifacts/a6700-boot/plugins/<build-id>) as lib<name>.dylib (macOS) or lib<name>.so.
# Plugin symbols resolve from the running QEMU (-undefined dynamic_lookup on macOS); one binary works
# with patched and unpatched QEMU (pc_gate_trace detects qemu_plugin_runctl_event with dlsym).
# A compile failure is reported but does not fail the QEMU build.
# Per build: plugins/<build-id>/ where build-id is the frozen bin tag (A6700_BIN_ID), else the
# PRIVATE_DIR name ("shared" without one), so a build never overwrites another build's plugin.
BUILD_ID="shared"; [ -n "$PRIVATE" ] && BUILD_ID="$(basename "$PRIVATE")"; [ -n "$BIN_TAG" ] && BUILD_ID="$BIN_TAG"
# <repo> is the prism-research checkout (it owns artifacts/): PRISM_RESEARCH_ROOT, else the checkout
# containing this directory (pre-split layout), else a sibling clone beside the emulators repository.
RESEARCH=""
for cand in "$PRISM_RESEARCH_ROOT" "$HERE/../.." "$HERE/../../../prism-research" "$HERE/../../../bionz-x-research"; do
  [ -n "$cand" ] && [ -f "$cand/tools/research/a6700_run.py" ] && { RESEARCH="$(cd "$cand" && pwd)"; break; }
  [ -n "$PRISM_RESEARCH_ROOT" ] && break
done
if [ -z "$PLUGIN_OUT" ]; then
  [ -n "$RESEARCH" ] || { echo "build_qemu.sh: no prism-research checkout found; set PRISM_RESEARCH_ROOT or PLUGIN_OUT" >&2; exit 2; }
  PLUGIN_OUT="$RESEARCH/artifacts/a6700-boot/plugins/$BUILD_ID"
fi
mkdir -p "$PLUGIN_OUT"; PLUGIN_OUT="$(cd "$PLUGIN_OUT" && pwd)"
for csrc in "$HERE"/tools/*.c; do
  [ -f "$csrc" ] || continue
  pname="$(basename "$csrc" .c)"
  if out="$(bash "$HERE/build_plugin.sh" "$SRC" "$pname" "$PLUGIN_OUT")"; then
    so="${out#PLUGIN=}"
    echo "PLUGIN=$so sha256=$(sha256_of "$so")"
  else
    echo "WARNING: plugin build failed: $csrc" >&2
  fi
done
# Snapshot layout drift against the pinned rungs (F-054 follow-up): caught here, not at load time.
if [ -n "$RESEARCH" ] && [ -f "$RESEARCH/tools/research/a6700_layout.py" ]; then
  if ! (cd "$RESEARCH" && python3 -m tools.research.a6700_layout check-build "$SRC/$BDIR/qemu-system-aarch64"); then
    echo "WARNING: snapshot layout check did not pass (see above)" >&2
    [ "$A6700_LAYOUT_STRICT" = 1 ] && exit 3
  fi
  # P-004 E3: machine identity (hash of the vmstate layout and machine struct definitions) of a frozen
  # binary, per pinned rung, recorded as bins/<id>/machine-identity.json; the research tools accept a
  # rung load when this identity matches the rung's record (binary hash then is information only).
  if [ -n "$BIN_TAG" ]; then
    (cd "$RESEARCH" && python3 -m tools.research.a6700_layout record-bin "$BIN_DIR/qemu-system-aarch64") \
      || echo "WARNING: machine identity of $BIN_TAG not recorded" >&2
  fi
fi
echo "QBIN=$QBIN_OUT"
