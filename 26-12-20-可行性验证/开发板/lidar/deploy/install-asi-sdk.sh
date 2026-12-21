#!/usr/bin/env bash
# Deploy ZWO ASI Camera SDK (libASICamera2 + header + udev rules) on Linux.
#
# Usage:
#   sudo ./deploy/install-asi-sdk.sh [/path/to/ASI_Camera_SDK.zip]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SDK_ZIP="${1:-${REPO_ROOT}/ASI_Camera_SDK.zip}"
RULES_SRC="${SCRIPT_DIR}/99-asi.rules"

if [[ "$(id -u)" -ne 0 ]]; then
    echo "Error: please run as root (e.g. sudo $0)" >&2
    exit 1
fi

if [[ ! -f "${SDK_ZIP}" ]]; then
    echo "Error: SDK archive not found: ${SDK_ZIP}" >&2
    exit 1
fi

ARCH="$(uname -m)"
case "${ARCH}" in
    aarch64|arm64) SDK_ARCH="armv8" ;;
    x86_64)        SDK_ARCH="x64" ;;
    i686|i386)     SDK_ARCH="x86" ;;
    armv7l)        SDK_ARCH="armv7" ;;
    armv6l)        SDK_ARCH="armv6" ;;
    *)
        echo "Error: unsupported architecture: ${ARCH}" >&2
        exit 1
        ;;
esac

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TMP_DIR}"' EXIT

echo "[1/4] Extracting Linux SDK from ${SDK_ZIP} (arch=${ARCH} -> ${SDK_ARCH})..."
TAR_ENTRY="$(unzip -Z1 "${SDK_ZIP}" | grep -E 'ASI_linux_mac_SDK_V[^/]+\.tar\.bz2$' | head -n 1)"
if [[ -z "${TAR_ENTRY}" ]]; then
    echo "Error: ASI_linux_mac_SDK_*.tar.bz2 not found inside ${SDK_ZIP}" >&2
    exit 1
fi
unzip -p "${SDK_ZIP}" "${TAR_ENTRY}" | tar -xj -C "${TMP_DIR}"

SDK_DIR="$(find "${TMP_DIR}" -maxdepth 1 -mindepth 1 -type d -name 'ASI_linux_mac_SDK_*' | head -n 1)"
if [[ -z "${SDK_DIR}" ]]; then
    echo "Error: extracted SDK directory not found" >&2
    exit 1
fi

LIB_DIR="${SDK_DIR}/lib/${SDK_ARCH}"
SO_REAL="$(find "${LIB_DIR}" -maxdepth 1 -type f -name 'libASICamera2.so.*' | head -n 1)"
if [[ -z "${SO_REAL}" ]]; then
    echo "Error: libASICamera2.so.* not found in ${LIB_DIR}" >&2
    exit 1
fi
SO_NAME="$(basename "${SO_REAL}")"

echo "[2/4] Installing ${SO_NAME} and ASICamera2.h into /usr/local..."
install -d -m 0755 /usr/local/lib /usr/local/include
install -m 0755 "${SO_REAL}" "/usr/local/lib/${SO_NAME}"
ln -sfn "${SO_NAME}" /usr/local/lib/libASICamera2.so
install -m 0644 "${SDK_DIR}/include/ASICamera2.h" /usr/local/include/ASICamera2.h
ldconfig

echo "[3/4] Installing udev rule /etc/udev/rules.d/99-asi.rules..."
if [[ -f "${RULES_SRC}" ]]; then
    install -m 0644 "${RULES_SRC}" /etc/udev/rules.d/99-asi.rules
else
    tr -d '\r' < "${SDK_DIR}/lib/asi.rules" > /etc/udev/rules.d/99-asi.rules
    chmod 0644 /etc/udev/rules.d/99-asi.rules
fi

udevadm control --reload-rules
udevadm trigger --action=add --subsystem-match=usb --attr-match=idVendor=03c3
udevadm settle --timeout=5 || true

# Ensure usbfs_memory_mb is immediately >= 200 even if no camera was attached during install
if [[ -w /sys/module/usbcore/parameters/usbfs_memory_mb ]]; then
    CUR_MEM="$(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
    if [[ "${CUR_MEM}" -lt 200 ]]; then
        echo 200 > /sys/module/usbcore/parameters/usbfs_memory_mb
    fi
fi

echo "[4/4] Verifying deployment..."
ldconfig -p | grep libASICamera2 || true
echo "usbfs_memory_mb = $(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
for dev in /sys/bus/usb/devices/*; do
    if [[ -f "${dev}/idVendor" ]] && [[ "$(cat "${dev}/idVendor")" == "03c3" ]]; then
        BUS="$(printf '%03d' "$(cat "${dev}/busnum")")"
        NUM="$(printf '%03d' "$(cat "${dev}/devnum")")"
        ls -l "/dev/bus/usb/${BUS}/${NUM}"
    fi
done
echo "Done."
