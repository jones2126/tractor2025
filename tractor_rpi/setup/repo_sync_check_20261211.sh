#!/bin/bash
# 2026-12-11: fast-forward boot sync and a current-boot result for Startup.
set -u
repo=${1:?repository path required}
status_dir=/run/tractor-repo-sync
log_file=/var/log/repo_sync.log
host=$(hostname)
local_commit=''
remote_commit=''

finish() {
    local result=$1 detail=$2 temporary
    temporary=$(mktemp "$status_dir/.status.XXXXXX") || exit 1
    printf '%s\n' "$result" "$local_commit" "$remote_commit" "$detail" > "$temporary" &&
        mv -f "$temporary" "$status_dir/status" || exit 1
    printf '%s [%s] %s\n' "$(date -Is)" "$result" "$detail" >> "$log_file"
    curl -fsS --max-time 5 -H "Title: $host repository $result" --data-binary "$detail" \
        "https://ntfy.sh/rpi-$host-jones2126" > /dev/null 2>&1 || true
    [[ "$result" == ok ]] && exit 0
    exit 1
}

# A rerun must not leave a previous success visible while fetching.
rm -f "$status_dir/status" || exit 1
cd "$repo" || finish failed 'Could not open the tractor repository.'
local_commit=$(git rev-parse --verify HEAD 2>> "$log_file") || finish failed 'Could not read HEAD.'
branch=$(git symbolic-ref --short HEAD 2>> "$log_file") || finish failed 'HEAD is detached.'
[[ "$branch" == main ]] || finish failed 'The tractor checkout is not on main.'
dirty=$(git status --porcelain --untracked-files=no 2>> "$log_file") || finish failed 'Could not check tracked changes.'
[[ -z "$dirty" ]] || finish failed 'Tracked files have local changes. Review git status.'
if ! timeout 75 env GIT_TERMINAL_PROMPT=0 git fetch origin main >> "$log_file" 2>&1; then
    finish failed 'GitHub fetch failed. See /var/log/repo_sync.log.'
fi
remote_commit=$(git rev-parse --verify FETCH_HEAD 2>> "$log_file") || finish failed 'Could not read fetched main.'
if [[ "$local_commit" != "$remote_commit" ]]; then
    git merge-base --is-ancestor "$local_commit" "$remote_commit" || \
        finish failed 'Local main is ahead of or diverged from fetched main.'
    git merge --ff-only "$remote_commit" >> "$log_file" 2>&1 || finish failed 'Fast-forward failed. See /var/log/repo_sync.log.'
    local_commit=$(git rev-parse --verify HEAD 2>> "$log_file") || finish failed 'Could not verify HEAD after update.'
fi
[[ "$local_commit" == "$remote_commit" ]] || finish failed 'HEAD differs from fetched main.'
finish ok "Tractor01 main matches fetched GitHub main at ${local_commit:0:12}."
