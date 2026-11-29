#!/usr/bin/env bash
# Patch a Linux kernel tree with i915_rs, build bzImage + signed modules,
# assemble the pure-Rust UKI (never touching cachyos.efi), and sign with sbctl.
#
# Usage:
#   rebuild-uki.sh [options]
#
# Options:
#   --kernel <dir>   Linux kernel source tree (default: ~/dev/safeGPU/linux-7.3.6)
#   --repo <dir>     rust-intel-i915 repo directory (default: auto-detected)
#   --full           Full `make bzImage modules` + `modules_install` (auto if new kernel)
#   --va             Also rebuild & install /usr/lib/dri/i915_rs_drv_video.so
#   --oneshot        Run `bootctl set-oneshot <uki>` after signing
#   --default        Run `bootctl set-default <uki>` after signing
#   --dry-run        Show resolved paths and steps without modifying anything
#   -h, --help       Show this help

set -euo pipefail

SAFEGPU_DIR="${SAFEGPU_DIR:-$HOME/dev/safeGPU}"
SCRIPT_PATH="$(readlink -f "$0")"
SCRIPT_DIR="$(cd "$(dirname "$SCRIPT_PATH")" && pwd)"
DEFAULT_REPO="$(cd "$SCRIPT_DIR/.." && pwd)"
if [ ! -f "$DEFAULT_REPO/kernel/install.sh" ]; then
    DEFAULT_REPO="$SAFEGPU_DIR/repo"
fi

KERNEL_TREE="$SAFEGPU_DIR/linux-7.3.6"
REPO_DIR="$DEFAULT_REPO"
FULL_BUILD=0
BUILD_VA=0
BOOT_MODE=""
DRY_RUN=0
JOBS="$(nproc 2>/dev/null || echo 4)"

usage() {
    sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --kernel)  KERNEL_TREE="$2"; shift 2 ;;
        --repo)    REPO_DIR="$2"; shift 2 ;;
        --full)    FULL_BUILD=1; shift ;;
        --va)      BUILD_VA=1; shift ;;
        --oneshot) BOOT_MODE="oneshot"; shift ;;
        --default) BOOT_MODE="default"; shift ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

INSTALL_SH="$REPO_DIR/kernel/install.sh"
MKINITCPIO_CONF="$SAFEGPU_DIR/safegpu-mkinitcpio.conf"
CMDLINE_FILE="$SAFEGPU_DIR/safegpu-cmdline"
OS_RELEASE_FILE="$SAFEGPU_DIR/safegpu-os-release"

for required in "$INSTALL_SH" "$MKINITCPIO_CONF" "$CMDLINE_FILE"; do
    if [ ! -f "$required" ]; then
        echo "Error: missing required file: $required" >&2
        exit 1
    fi
done

if [ ! -d "$KERNEL_TREE" ] || [ ! -f "$KERNEL_TREE/Makefile" ]; then
    echo "Error: not a Linux kernel source tree: $KERNEL_TREE" >&2
    exit 1
fi

if [ ! -f "$KERNEL_TREE/.config" ]; then
    echo "Error: missing $KERNEL_TREE/.config (copy a working .config and run 'make olddefconfig' first)" >&2
    exit 1
fi

KERNELRELEASE="$(make -s -C "$KERNEL_TREE" kernelrelease </dev/null)"
BASE_VER="${KERNELRELEASE%%-*}"
VMLINUZ_PATH="/boot/vmlinuz-${KERNELRELEASE}"
UKI_NAME="i915-rs-${BASE_VER}.efi"
UKI_PATH="/boot/EFI/Linux/${UKI_NAME}"
MOD_DIR="/lib/modules/${KERNELRELEASE}"
CFG_HASH_FILE="${MOD_DIR}/.i915-rs-config-hash"
VMLINUX_HASH_FILE="${MOD_DIR}/.i915-rs-vmlinux-hash"
CUR_CFG_HASH="$(sha256sum "$KERNEL_TREE/.config" | awk '{print $1}')"
STRICT_BTF=0
if grep -q '^CONFIG_DEBUG_INFO_BTF_MODULES=y$' "$KERNEL_TREE/.config" \
   && ! grep -q '^CONFIG_MODULE_ALLOW_BTF_MISMATCH=y$' "$KERNEL_TREE/.config"; then
    STRICT_BTF=1
fi

if [ ! -d "$MOD_DIR" ]; then
    FULL_BUILD=1
elif [ ! -f "$CFG_HASH_FILE" ] || [ "$(cat "$CFG_HASH_FILE" 2>/dev/null || true)" != "$CUR_CFG_HASH" ]; then
    echo "Notice: .config changed since last full module install -> forcing --full rebuild"
    FULL_BUILD=1
fi

SIG_HASH="$(sed -n 's/^CONFIG_MODULE_SIG_HASH="\(.*\)"$/\1/p' "$KERNEL_TREE/.config")"
SIG_HASH="${SIG_HASH:-sha512}"
SIG_KEY_REL="$(sed -n 's/^CONFIG_MODULE_SIG_KEY="\(.*\)"$/\1/p' "$KERNEL_TREE/.config")"
SIG_KEY_REL="${SIG_KEY_REL:-certs/signing_key.pem}"
SIG_KEY="$KERNEL_TREE/$SIG_KEY_REL"
SIG_CERT="$KERNEL_TREE/certs/signing_key.x509"

echo "=== SafeGPU Pure-Rust UKI Rebuild ==="
echo "  Repo:          $REPO_DIR"
echo "  Kernel tree:   $KERNEL_TREE"
echo "  Kernelrelease: $KERNELRELEASE"
echo "  Build mode:    $([ "$FULL_BUILD" -eq 1 ] && echo 'full (bzImage + all modules)' || echo 'incremental (bzImage + i915_rs + snd-hda-core)')"
echo "  Rebuild VA:    $([ "$BUILD_VA" -eq 1 ] && echo 'yes' || echo 'no')"
echo "  Kernel image:  $VMLINUZ_PATH"
echo "  UKI output:    $UKI_PATH (cachyos.efi untouched)"
if [ -n "$BOOT_MODE" ]; then
    echo "  Bootctl:       set-${BOOT_MODE} ${UKI_NAME}"
fi

if [ "$DRY_RUN" -eq 1 ]; then
    echo "[dry-run] Everything looks valid; exiting without changes."
    exit 0
fi

# Authenticate sudo upfront so the script does not pause halfway through.
run_sudo() {
    if [ ! -t 0 ] && [ -n "${SUDO_ASKPASS:-}" ]; then
        sudo -A "$@"
    else
        sudo "$@"
    fi
}
run_sudo -v

echo ""
echo "[1/6] Installing Rust driver & bindings into $KERNEL_TREE ..."
sh "$INSTALL_SH" "$KERNEL_TREE"

echo ""
echo "[2/6] Building kernel and in-tree modules ($JOBS jobs) ..."
if [ "$FULL_BUILD" -eq 1 ]; then
    make -C "$KERNEL_TREE" -j"$JOBS" bzImage modules </dev/null
else
    make -C "$KERNEL_TREE" -j"$JOBS" bzImage </dev/null
    CUR_VMLINUX_HASH="$(sha256sum "$KERNEL_TREE/vmlinux" | awk '{print $1}')"
    if [ "$STRICT_BTF" -eq 1 ] && [ "$(cat "$VMLINUX_HASH_FILE" 2>/dev/null || true)" != "$CUR_VMLINUX_HASH" ]; then
        echo "Notice: vmlinux BTF changed (CONFIG_DEBUG_INFO_BTF_MODULES=y) -> promoting to full module rebuild"
        FULL_BUILD=1
        make -C "$KERNEL_TREE" -j"$JOBS" modules </dev/null
    else
        make -C "$KERNEL_TREE" -j"$JOBS" drivers/gpu/drm/i915_rs/i915_rs.ko </dev/null
        make -C "$KERNEL_TREE" -j"$JOBS" KBUILD_MODPOST_WARN=1 sound/hda/core/snd-hda-core.ko </dev/null
    fi
fi

echo ""
echo "[3/6] Signing and installing modules into $MOD_DIR ..."
if [ "$FULL_BUILD" -eq 1 ]; then
    run_sudo make -C "$KERNEL_TREE" INSTALL_MOD_STRIP=1 modules_install </dev/null
    printf '%s\n' "$CUR_CFG_HASH" | run_sudo tee "$CFG_HASH_FILE" >/dev/null
    sha256sum "$KERNEL_TREE/vmlinux" | awk '{print $1}' | run_sudo tee "$VMLINUX_HASH_FILE" >/dev/null
else
    sign_and_install_mod() {
        local rel_ko="$1"
        local src="$KERNEL_TREE/$rel_ko"
        local dst_dir="$MOD_DIR/kernel/$(dirname "$rel_ko")"
        local base
        base="$(basename "$rel_ko")"
        local tmp_ko
        tmp_ko="$(mktemp "/tmp/${base}.XXXXXX")"
        cp "$src" "$tmp_ko"
        if [ -f "$SIG_KEY" ] && [ -f "$SIG_CERT" ] && [ -x "$KERNEL_TREE/scripts/sign-file" ]; then
            "$KERNEL_TREE/scripts/sign-file" "$SIG_HASH" "$SIG_KEY" "$SIG_CERT" "$tmp_ko"
        else
            echo "Warning: module signing key/tool not found; installing unsigned $base" >&2
        fi
        zstd -f -q "$tmp_ko" -o "${tmp_ko}.zst"
        run_sudo install -Dm644 "${tmp_ko}.zst" "$dst_dir/${base}.zst"
        rm -f "$tmp_ko" "${tmp_ko}.zst"
    }

    sign_and_install_mod "drivers/gpu/drm/i915_rs/i915_rs.ko"
    sign_and_install_mod "sound/hda/core/snd-hda-core.ko"
    run_sudo depmod -a "$KERNELRELEASE"
fi

if [ "$BUILD_VA" -eq 1 ]; then
    echo ""
    echo "[3b/6] Building and installing pure-Rust VA-API driver ..."
    cargo build --release --manifest-path "$REPO_DIR/va/Cargo.toml"
    run_sudo install -Dm755 "$REPO_DIR/target/release/libi915_rs_drv_video.so" /usr/lib/dri/i915_rs_drv_video.so
fi

echo ""
echo "[4/6] Installing bzImage and generating UKI ($UKI_PATH) ..."
run_sudo install -Dm644 "$KERNEL_TREE/arch/x86/boot/bzImage" "$VMLINUZ_PATH"

TMP_OS_RELEASE="$(mktemp /tmp/i915-rs-os-release.XXXXXX)"
trap 'rm -f "$TMP_OS_RELEASE"' EXIT
cat > "$TMP_OS_RELEASE" <<EOF
NAME="i915-rs Kernel"
PRETTY_NAME="CachyOS (i915-rs ${BASE_VER})"
ID=cachyos
ID_LIKE=arch
BUILD_ID=i915-rs
EOF

run_sudo mkinitcpio \
    -c "$MKINITCPIO_CONF" \
    -k "$KERNELRELEASE" \
    --kernelimage "$VMLINUZ_PATH" \
    --cmdline "$CMDLINE_FILE" \
    --osrelease "$TMP_OS_RELEASE" \
    -U "$UKI_PATH"

echo ""
echo "[5/6] Signing kernel and UKI with sbctl ..."
run_sudo sbctl sign -s "$VMLINUZ_PATH"
run_sudo sbctl sign -s "$UKI_PATH"

echo ""
echo "[6/6] Verifying Secure Boot signatures ..."
run_sudo sbctl verify | grep -E "i915-rs|${KERNELRELEASE}" || true

if [ "$BOOT_MODE" = "oneshot" ]; then
    run_sudo bootctl set-oneshot "$UKI_NAME"
    echo "Set bootctl oneshot -> $UKI_NAME"
elif [ "$BOOT_MODE" = "default" ]; then
    run_sudo bootctl set-default "$UKI_NAME"
    echo "Set bootctl default -> $UKI_NAME"
fi

echo ""
echo "Done! Built & signed: $UKI_PATH"
