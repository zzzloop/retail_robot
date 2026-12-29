#!/usr/bin/env bash
# Run on the IPC. Only the explicit power-test / save-power-off modes change settings.
set -euo pipefail
export LC_ALL=C
mode=${1:-check}
server=${RETAIL_SERVER_IP:-192.168.50.227}
case "$mode" in
    check|watch|power-test|save-power-off) ;;
    *) echo "Usage: bash scripts/wifi_link.sh [check|watch|power-test|save-power-off]" >&2; exit 2 ;;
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
if [[ "$mode" == save-power-off ]]; then
    uuid=$(nmcli -t -f UUID,DEVICE connection show --active | awk -F: -v dev="$dev" '$2==dev {print $1}')
    [[ "$uuid" =~ ^[0-9a-fA-F-]{36}$ ]] || { echo "No active NetworkManager profile" >&2; exit 1; }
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
cleanup() {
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
}
trap cleanup EXIT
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
