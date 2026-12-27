# PID 1 only. The VMM must never inherit a mount on the AHCI controller.
esp=/mnt/esp
cache=/tmp/chimera_aot.bin
dest=$esp/CHIMERA/AOTCACHE.BIN
esp_find() {
    for d in /sys/block/sd*; do
        sz="$(cat "$d/size" 2>/dev/null || echo 0)"
        [ "$sz" -ge 131072 ] && [ "$sz" -le 2097152 ] 2>/dev/null || continue
        case "$(readlink -f "$d")" in */0000:00:11.0/*) ;; *) continue ;; esac
        dev=/dev/${d##*/}1
        [ -b "$dev" ] || continue
        mount -t vfat -o ro,nodev,nosuid,noexec "$dev" "$esp" || continue
        if [ -s "$esp/EFI/BOOT/BOOTAA64.EFI" ] && [ ! -d "$esp/EFI/Microsoft" ]; then
            esp_sectors="$sz"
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
    if [ -n "${CHIMERA_AOT_MAX_MB:-}" ]; then
        mb="$CHIMERA_AOT_MAX_MB"
    else
        # Auto-size AOT cache budget from appliance ESP size (up to 832 MiB on 1024 MiB ESP).
        mb=104
        for d in /sys/block/sd*; do
            sz="$(cat "$d/size" 2>/dev/null || echo 0)"
            if [ "$sz" -ge 524288 ] && [ "$sz" -le 2097152 ] 2>/dev/null; then
                case "$(readlink -f "$d")" in
                    */0000:00:11.0/*)
                        esp_mb=$((sz / 2048))
                        mb=$((esp_mb - 128))
                        [ "$mb" -gt 832 ] && mb=832
                        [ "$mb" -lt 104 ] && mb=104
                        break
                        ;;
                esac
            fi
        done
    fi
    case "$mb" in
        [1-9]|[1-9][0-9]|[1-7][0-9][0-9]|8[0-2][0-9]|83[0-2]) ;;
        *) mb=104 ;;
    esac
}
aot_stamp() {
    # Fast-path: use build-baked stamp for /bin/qemu-system-x86_64 without fork+exec.
    if [ "$1" = "/bin/qemu-system-x86_64" ] && [ -r /etc/aot_stamp ]; then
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
    aot_stamp /bin/qemu-system-x86_64 || return 0
    export LC_HVDBT_AOT_CACHE="$cache" LC_HVDBT_AOT_MAX_MB="$mb"
    export LC_HVDBT_AOT_USER_ONLY=1
    export LC_HVDBT_AOT_BUILD_STAMP="$stamp"
    export CHIMERA_AOT_STAGE_DONE="/tmp/.aot_stage_done"
    rm -f /tmp/.aot_stage_done /tmp/.aot_persist
    # Stage AOT cache asynchronously so Boot Picker renders immediately;
    # VMM waits for /tmp/.aot_stage_done before tr_init() or AHCI passthrough.
    (
        if esp_find; then
            echo 1 > /tmp/.aot_persist
            if [ -s "$dest" ] && [ "$(stat -c%s "$dest")" -le $((mb*1048576)) ]; then
                t0_up="$(cut -d' ' -f1 /proc/uptime 2>/dev/null || echo 0)"
                dd if="$dest" of="$cache" bs=4M 2>/dev/null && {
                    t1_up="$(cut -d' ' -f1 /proc/uptime 2>/dev/null || echo 0)"
                    echo "[AOT] staged $(stat -c%s "$cache") bytes from $dev (${t0_up}s->${t1_up}s)"
                }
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
    old_kb=0
    if [ -f "$dest" ]; then
        old_bytes=$(stat -c%s "$dest" 2>/dev/null || echo 0)
        old_kb=$(((old_bytes+1023)/1024))
    fi
    need_kb=$(((bytes+1023)/1024+4096))
    echo "[AOT] $dev free=$free KiB old=$old_kb KiB cache=$bytes bytes"
    if ! [ $((free + old_kb)) -ge "$need_kb" ]; then
        echo "[AOT] insufficient space"
    elif ! mount -o remount,rw "$dev" "$esp"; then
        echo "[AOT] remount failed"
    else
        # If there is not enough free space for two copies simultaneously, remove the
        # superseded cache first (it is already staged in tmpfs / stale) before writing.
        if [ "$free" -lt "$need_kb" ] && [ -f "$dest" ]; then
            rm -f "$dest" "$dest.tmp"
        fi
        if mkdir -p "$esp/CHIMERA" &&
            dd if="$cache" of="$dest.tmp" bs=65536 conv=fsync &&
            mv -f "$dest.tmp" "$dest"; then
            sync
            echo "[AOT] saved $bytes bytes to $dev"
            ok=0
        else
            echo "[AOT] write or rename failed"
        fi
    fi
    esp_drop
    return "$ok"
}
