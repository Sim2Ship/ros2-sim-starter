#!/bin/bash
# Prints one tab-separated metrics row for the Sim2Ship ops dashboard.
# Columns: date, stars, forks, watchers, views_14d, uniques_14d, clones_14d,
#          waitlist_total, site_health, ci_status, fresh_build
set -euo pipefail
R=${REPO:-Sim2Ship/ros2-sim-starter}
repo=$(gh api "repos/$R" --jq '[.stargazers_count,.forks_count,.subscribers_count]|@tsv')
views=$(gh api "repos/$R/traffic/views" --jq '[.count,.uniques]|@tsv')
clones=$(gh api "repos/$R/traffic/clones" --jq '.count')
waitlist=$(gh api "repos/$R/issues?state=all&per_page=100" --paginate \
  --jq '[.[] | select(.pull_request|not) | select(.title|startswith("Pro waitlist"))] | length' \
  | awk '{s+=$1} END {print s+0}')
# Latest run of a workflow on main: success / failure / in_progress / "no runs".
latest_run() {
  gh api "repos/$R/actions/workflows/$1/runs?per_page=1&branch=main" > /tmp/run.json 2>/dev/null \
    || { echo "no runs"; return; }
  jq -r '.workflow_runs[0] | if . == null then "no runs" else (.conclusion // .status) end' /tmp/run.json
}
# Result of one job in the latest daily-health run.
health_job() {
  gh api "repos/$R/actions/workflows/health.yml/runs?per_page=1" > /tmp/health.json 2>/dev/null \
    || { echo "no runs"; return; }
  id=$(jq -r '.workflow_runs[0].id // empty' /tmp/health.json)
  [ -z "$id" ] && { echo "no runs"; return; }
  gh api "repos/$R/actions/runs/$id/jobs" \
    --jq ".jobs[] | select(.name==\"$1\") | (.conclusion // .status)"
}
printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$(date -u +%F)" "$repo" "$views" "$clones" "$waitlist" "$(health_job site)" "$(latest_run ci.yml)" "$(health_job fresh-build)"
