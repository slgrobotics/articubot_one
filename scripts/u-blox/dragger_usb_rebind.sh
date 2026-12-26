#!/usr/bin/env bash

# Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
# by AI and likely has not been reviewed by a human.
#
# Restore Dragger's F9P serial ports after the USB drivers have stopped.
#
# Keep both receivers powered to preserve their active RAM configuration.
# Run from the ROS workspace root after stopping the parent launch.
#
#     sudo src/articubot_one/scripts/u-blox/dragger_usb_rebind.sh
#
# Only unbound control interfaces are attached. No receiver commands are sent.

set -euo pipefail

if (( $# )); then
    echo "Usage: sudo $0" >&2
    exit 2
fi

usb=/sys/bus/usb
serials=(d84cb288de bc405281dc)
aliases=(/dev/ttyGPS_MAIN /dev/ttyGPS_SEC)
interfaces=()

fail() {
    echo "ERROR: $*" >&2
    exit 1
}

echo "Checking 1546:01a9 receivers for cdc_acm recovery"
for i in 0 1; do
    echo "${aliases[i]} expected serial ${serials[i]}"
done
(( EUID == 0 )) || fail "Run with sudo after stopping the GPS launch."
command -v fuser >/dev/null || fail "Install psmisc for fuser."
command -v udevadm >/dev/null || fail "udevadm is required."

# Check both boards before any bind. libusb can hold the USB device even
# when there is no ttyACM device for fuser to inspect.
for device in "$usb"/devices/*; do
    [[ -r $device/serial && -r $device/idVendor && -r $device/idProduct ]] || continue
    [[ $(<"$device/idVendor") == 1546 && $(<"$device/idProduct") == 01a9 ]] || continue
    serial=$(<"$device/serial")
    case "$serial" in
        "${serials[0]}") i=0 ;;
        "${serials[1]}") i=1 ;;
        *) continue ;;
    esac
    [[ -z ${interfaces[i]:-} ]] || fail "Duplicate serial $serial."
    iface="${device##*/}:1.0"
    [[ -d $usb/devices/$iface ]] || fail "Missing control interface $iface."
    printf -v node '/dev/bus/usb/%03d/%03d' "$(<"$device/busnum")" "$(<"$device/devnum")"
    [[ -c $node ]] || fail "Missing USB device $node."
    echo "$serial on $iface ($node)"
    if fuser -s "$node"; then
        fail "$node is busy. Stop its owner and parent launch before retrying."
    fi
    driver="$usb/devices/$iface/driver"
    if [[ -L $driver && $(readlink -f "$driver") != "$usb/drivers/cdc_acm" ]]; then
        fail "$iface is claimed by $(readlink "$driver"). Leaving it attached."
    fi
    interfaces[i]=$iface
done

for i in 0 1; do
    [[ -n ${interfaces[i]:-} ]] || fail "Missing receiver ${serials[i]}. Check lsusb and USB serials."
done

for iface in "${interfaces[@]}"; do
    if [[ -L $usb/devices/$iface/driver ]]; then
        echo "$iface already bound to cdc_acm"
        continue
    fi
    [[ -e $usb/drivers/cdc_acm/bind ]] || fail "Load cdc_acm with sudo modprobe cdc_acm and retry."
    echo "Binding $iface to cdc_acm"
    printf '%s\n' "$iface" > "$usb/drivers/cdc_acm/bind"
done

udevadm settle --timeout=10
for i in 0 1; do
    port=${aliases[i]}
    [[ -c $port ]] || fail "$port missing. Check the tty rules in /etc/udev/rules.d/99-robot.rules."
    tty=$(readlink -f "$port")
    [[ -d $usb/devices/${interfaces[i]}/tty/${tty##*/} ]] ||
        fail "$port does not belong to ${serials[i]}. Check USB cabling and udev rules."
    echo "OK $port -> $tty (${serials[i]})"
done
