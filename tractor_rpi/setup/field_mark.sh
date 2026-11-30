# Tractor01 operator notes, updated 2026-11-30. Source from al's ~/.bashrc.
# Keep notes alongside daily telemetry, outside sealed/checksummed segments.
unalias mark 2>/dev/null || true
function mark {
    if (( $# == 0 )); then
        printf 'Usage: mark "your field-test note"\n' >&2
        return 2
    fi
    local day timestamp log_dir log_file note
    IFS='|' read -r day timestamp < <(python3 -c 'from datetime import datetime; from zoneinfo import ZoneInfo; stamp=datetime.now(ZoneInfo("America/New_York")); print(stamp.strftime("%Y-%m-%d")+"|"+stamp.isoformat(timespec="seconds"))') || return 1
    timestamp="${timestamp%$'\r'}"
    log_dir="$HOME/field_logs/$day"
    log_file="$log_dir/operator_notes_$day.txt"
    note="$*"
    note="${note//$'\n'/ }"
    note="${note//$'\r'/ }"
    mkdir -p -- "$log_dir" || return 1
    printf '%s %s\n' "$timestamp" "$note" | tee -a -- "$log_file"
}
