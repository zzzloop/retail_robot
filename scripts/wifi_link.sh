#!/usr/bin/env bash
# Run on the IPC. AP tests reconnect Wi-Fi, so run them from a local console.
set -euo pipefail
export LC_ALL=C
mode=${1:-check}
server=${RETAIL_SERVER_IP:-192.168.50.227}
case "$mode" in
    check|watch|power-test|save-power-off|ap-test|save-ap) ;;
    *) echo "Usage: bash scripts/wifi_link.sh [check|watch|power-test|save-power-off|ap-test|save-ap BSSID]" >&2; exit 2 ;;
esac
route=$(ip -4 route get "$server")
dev=$(awk 'NR==1 {for(i=1;i<NF;i++) if($i=="dev"){print $(i+1); exit}}' <<<"$route")
if [[ -z "$dev" ]]; then
    echo "No route to $server" >&2
    exit 1
fi
echo "$route"
if command -v nmcli >/dev/null; then
    nmcli -f GENERAL.DEVICE,GENERAL.TYPE,GENERAL.DRIVER,GENERAL.STATE device show "$dev" || true
    nmcli -f IN-USE,FREQ,CHAN,SIGNAL device wifi list ifname "$dev" --rescan no |
        awk 'NR == 1 || $1 == "*" || ($1 >= 5000 && $1 < 6000 && ++seen <= 12)' || true
fi
has_iw=false
if command -v iw >/dev/null && iw dev "$dev" info >/dev/null 2>&1; then
    has_iw=true
    iw dev "$dev" link || true
    iw dev "$dev" get power_save || true
else
    echo "iw unavailable or $dev is not a Wi-Fi interface." >&2
fi
if [[ "$mode" == check ]]; then
    if "$has_iw"; then
        phy=$(iw dev "$dev" info | awk '$1=="wiphy" {print "phy"$2; exit}')
        iw phy "$phy" info | awk '/\* 5[0-9][0-9][0-9] MHz/ && !/disabled/ {print $2}' |
            awk '{freq=freq " " $1} END {print "5 GHz frequencies listed by driver (MHz):" freq}' || true
    fi
    journalctl -u NetworkManager -u wpa_supplicant --since '10 minutes ago' --no-pager |
        grep -Ei 'scann|roam|deauth|disconnect|associat|authenticat|timed out|reason=' | tail -n 30 || true
    exit 0
fi
if [[ "$mode" != watch && "$has_iw" == false ]]; then
    echo "No verified Wi-Fi device. No profile was changed." >&2
    exit 1
fi
if [[ "$mode" == save-power-off || "$mode" == ap-test || "$mode" == save-ap ]]; then
    uuid=$(nmcli -t -f UUID,DEVICE connection show --active | awk -F: -v dev="$dev" '$2==dev {print $1}')
    [[ "$uuid" =~ ^[0-9a-fA-F-]{36}$ ]] || { echo "No active NetworkManager profile" >&2; exit 1; }
fi
if [[ "$mode" == save-power-off ]]; then
    original=$(nmcli -g 802-11-wireless.powersave connection show uuid "$uuid")
    echo "Original profile power_save: $original"
    sudo iw dev "$dev" set power_save off
    iw dev "$dev" get power_save | grep -F ': off'
    sudo nmcli connection modify uuid "$uuid" 802-11-wireless.powersave 2
    echo "Power saving disabled for this device and profile. No reconnection requested."
    exit 0
fi
restore_power=false
event_pid=
event_log=
trial_uuid=
restore_connection=false
cleanup() {
    set +e
    if [[ -n "$event_pid" ]]; then
        kill "$event_pid" 2>/dev/null || true
        wait "$event_pid" 2>/dev/null || true
    fi
    if [[ -n "$event_log" ]]; then
        echo "Wireless events (Unix seconds):"
        grep -Ei 'scan|roam|deauth|disassoc|disconnect|connect|beacon loss' "$event_log" | tail -n 35 || true
        rm -f -- "$event_log"
    fi
    if "$restore_power"; then
        sudo iw dev "$dev" set power_save on
        iw dev "$dev" get power_save
    fi
    if "$restore_connection"; then
        echo "Restoring the original network profile..."
        if ! sudo nmcli --wait 30 connection up uuid "$uuid" ifname "$dev"; then
            echo "Restore failed. Retry locally: sudo nmcli connection up uuid $uuid ifname $dev" >&2
            exit 1
        fi
    fi
    if [[ -n "$trial_uuid" && "$trial_uuid" != "$uuid" ]]; then
        sudo nmcli connection delete uuid "$trial_uuid"
    fi
}
trap cleanup EXIT
if [[ "$mode" == ap-test || "$mode" == save-ap ]]; then
    link=$(iw dev "$dev" link)
    bssid=$(awk '/^Connected to / {print $3}' <<<"$link")
    freq=$(awk '$1=="freq:" {print $2}' <<<"$link")
    if [[ ! "$bssid" =~ ^([[:xdigit:]]{2}:){5}[[:xdigit:]]{2}$ || ! "$freq" =~ ^5[0-9]{3}$ ]]; then
        echo "Connect to the target 5 GHz AP first." >&2
        exit 1
    fi
    if [[ "$mode" == save-ap ]]; then
        if [[ "${2:-}" != "$bssid" ]]; then
            echo "Provide the tested BSSID, currently connected to $bssid." >&2
            exit 2
        fi
        old=$(nmcli -e no -g 802-11-wireless.bssid connection show uuid "$uuid")
        printf 'Restore the original setting with: sudo nmcli connection modify uuid %q 802-11-wireless.bssid %q\n' "$uuid" "$old"
        sudo nmcli connection modify uuid "$uuid" 802-11-wireless.bssid "$bssid"
        echo "Saved $bssid for the next connection. This profile will no longer roam."
        exit 0
    fi
    echo "Testing $bssid with a temporary profile. Wi-Fi will reconnect twice."
    trial_name="retail-ap-test-$$-$RANDOM"
    sudo nmcli connection clone --temporary uuid "$uuid" "$trial_name"
    candidate=$(nmcli -g connection.uuid connection show id "$trial_name")
    [[ "$candidate" =~ ^[0-9a-fA-F-]{36}$ && "$candidate" != "$uuid" ]] || exit 1
    trial_uuid=$candidate
    sudo nmcli connection modify --temporary uuid "$trial_uuid" connection.autoconnect no 802-11-wireless.bssid "$bssid"
    restore_connection=true
    sudo nmcli --wait 30 connection up uuid "$trial_uuid" ifname "$dev"
    actual=$(iw dev "$dev" link | awk '/^Connected to / {print $3}')
    [[ "$actual" == "$bssid" ]] || { echo "AP changed; aborting test." >&2; exit 1; }
    echo "AP lock active on $actual"
fi
if [[ "$mode" == power-test ]]; then
    power=$(iw dev "$dev" get power_save)
    if [[ "$power" == *": on" ]]; then
        sudo iw dev "$dev" set power_save off
        restore_power=true
        iw dev "$dev" get power_save | grep -F ': off'
    else
        echo "Power saving is already off or not supported. Measuring unchanged link."
    fi
fi
if "$has_iw" && command -v stdbuf >/dev/null; then
    event_log=$(mktemp)
    stdbuf -oL iw event -t > "$event_log" &
    event_pid=$!
fi
echo "Monitoring server reachability for 105s. Only changes in reachability are printed."
until_time=$((SECONDS+105))
previous=unknown
lost=0
total=0
while (( SECONDS < until_time )); do
    started=$SECONDS
    if ping -n -I "$dev" -c 1 -W 1 "$server" >/dev/null 2>&1; then
        state=reachable
    else
        state=unreachable
        lost=$((lost+1))
    fi
    total=$((total+1))
    if [[ "$state" != "$previous" ]]; then
        echo "$(date '+%F %T %s') $state"
        if "$has_iw"; then iw dev "$dev" link || true; fi
        previous=$state
    fi
    if (( SECONDS == started )); then sleep 1; fi
done
echo "Server ping loss: $lost/$total"
if "$has_iw"; then iw dev "$dev" get power_save || true; fi
