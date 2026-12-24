# PID 1 only. The VMM must never inherit a mount on the AHCI controller.
esp=/mnt/esp
cache=/tmp/chimera_aot.bin
dest=$esp/CHIMERA/AOTCACHE.BIN
esp_find() {
    for d in /sys/block/sd*; do
        [ "$(cat "$d/size" 2>/dev/null)" = 262144 ] || continue
        case "$(readlink -f "$d")" in */0000:00:11.0/*) ;; *) continue ;; esac
        dev=/dev/${d##*/}1
        [ -b "$dev" ] || continue
        mount -t vfat -o ro,nodev,nosuid,noexec "$dev" "$esp" || continue
        if [ -s "$esp/EFI/BOOT/BOOTAA64.EFI" ] && [ ! -d "$esp/EFI/Microsoft" ]; then
            return 0
        fi
        esp_drop
    done
    return 1
}
esp_drop() {
    umount "$esp" || { echo '[AOT] unmount failed, refusing handoff'; reboot -f; exit 1; }
}
aot_budget() {
    mb=${CHIMERA_AOT_MAX_MB:-64}
    case "$mb" in
        [1-9]|[1-9][0-9]|1[0-9][0-9]|2[0-4][0-9]|25[0-6]) ;;
        *) mb=64 ;;
    esac
}
aot_stamp() {
    # Fast-path: use build-baked stamp for /bin/chimeravm-vmm without fork+exec.
    if [ "$1" = "/bin/chimeravm-vmm" ] && [ -r /etc/aot_stamp ]; then
        IFS= read -r stamp < /etc/aot_stamp || stamp=
        case "$stamp" in
            0x????????????????)
                case "${stamp#0x}" in *[!0-9a-fA-F]*) ;; *) return 0 ;; esac ;;
        esac
    fi
    # Older appliances lack the query. Retain their conservative binary hash.
    stamp=$("$1" --print-aot-stamp 2>/dev/null) || stamp=
    case "$stamp" in
        0x????????????????)
            case "${stamp#0x}" in *[!0-9a-fA-F]*) ;; *) return 0 ;; esac ;;
    esac
    digest=$(sha256sum "$1") || return 1
    stamp=0x$(printf '%s' "$digest" | cut -c1-16)
}
aot_start() {
    [ "$CHIMERA_AOT" != 0 ] || return 0
    aot_budget
    mkdir -p "$esp"
    mount -t tmpfs -o size=$((mb*2+16))m tmpfs /tmp || return 0
    aot_stamp /bin/chimeravm-vmm || return 0
    export LC_HVDBT_AOT_CACHE="$cache" LC_HVDBT_AOT_MAX_MB="$mb"
    export LC_HVDBT_AOT_BUILD_STAMP="$stamp"
    export CHIMERA_AOT_STAGE_DONE="/tmp/.aot_stage_done"
    rm -f /tmp/.aot_stage_done /tmp/.aot_persist
    # Stage AOT cache asynchronously so Boot Picker renders immediately;
    # VMM waits for /tmp/.aot_stage_done before tr_init() or AHCI passthrough.
    (
        if esp_find; then
            echo 1 > /tmp/.aot_persist
            if [ -s "$dest" ] && [ "$(stat -c%s "$dest")" -le $((mb*1048576)) ]; then
                cp "$dest" "$cache" && echo "[AOT] staged $(stat -c%s "$cache") bytes from $dev"
            fi
            esp_drop
        else
            echo '[AOT] no appliance ESP, volatile only'
        fi
        : > /tmp/.aot_stage_done
    ) &
}
aot_save_esp() {
    local w=0
    while [ -n "${CHIMERA_AOT_STAGE_DONE:-}" ] && [ ! -e "$CHIMERA_AOT_STAGE_DONE" ] && [ "$w" -lt 100 ]; do
        usleep 50000
        w=$((w+1))
    done
    [ -f /tmp/.aot_persist ] && persist=1
    [ "$persist" = 1 ] || { echo "[AOT] persist=${persist:-unset}"; return 1; }
    [ -s "$cache" ] || { echo "[AOT] missing or empty $cache"; return 1; }
    n=0
    while ! esp_find; do
        if [ "$n" -ge 100 ]; then
            echo "[AOT] ESP timeout, driver=$(readlink /sys/bus/pci/devices/0000:00:11.0/driver || echo unbound)"
            ls -l /sys/block
            return 1
        fi
        usleep 100000
        n=$((n+1))
    done
    bytes=$(stat -c%s "$cache")
    ok=1
    free=$(df -k "$esp" | awk 'END{print $4}')
    echo "[AOT] $dev free=$free KiB cache=$bytes bytes"
    if ! [ "$free" -ge $(((bytes+1023)/1024+8192)) ]; then
        echo "[AOT] insufficient space"
    elif ! mount -o remount,rw "$dev" "$esp"; then
        echo "[AOT] remount failed"
    elif mkdir -p "$esp/CHIMERA" &&
        dd if="$cache" of="$dest.tmp" bs=65536 conv=fsync &&
        mv -f "$dest.tmp" "$dest"; then
        sync
        echo "[AOT] saved $bytes bytes to $dev"
        ok=0
    else
        echo "[AOT] write or rename failed"
    fi
    esp_drop
    return "$ok"
}
