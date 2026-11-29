#!/usr/bin/env bash
# OSMO gate: submit a workflow, wait for it, print the lead task's log, download its outputs,
# and turn the result into an exit code that CI (or a human) can act on.
#
#   ci/osmo_gate.sh <workflow.yaml> [--lead TASK] [--out DIR] [--timeout-min N] [-- <extra osmo submit args>]
#
# Exit codes (same contract as sim-harness gates):
#   0  workflow COMPLETED              -> the lead task exited 0 -> every SIL check passed
#   1  workflow FAILED and the lead task wrote a verdict (metrics.json) -> a test failed: fix your change
#   2  anything else (submit rejected, image pull, timeout, scheduler, no verdict) -> infrastructure problem
#
# Outputs: the workflow writes to s3://osmo/sil/<workflow_id>/ (see osmo/*.yaml). With --out the gate
# downloads them there and, inside GitHub Actions, writes workflow_id / status / out_dir to $GITHUB_OUTPUT.
set -uo pipefail

WF_FILE=""; LEAD=""; OUT=""; TIMEOUT_MIN=50; GPU_LOCK=""; EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --lead) LEAD="$2"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --timeout-min) TIMEOUT_MIN="$2"; shift 2 ;;
    --gpu-lock) GPU_LOCK=1; shift ;;
    --) shift; EXTRA=("$@"); break ;;
    *) WF_FILE="$1"; shift ;;
  esac
done
[ -n "$WF_FILE" ] || { echo "usage: $0 <workflow.yaml> [--lead TASK] [--out DIR] [--gpu-lock] [-- extra submit args]"; exit 2; }

# Run from the repo root (note: `files: localpath:` in a workflow resolves relative to the YAML file itself).
cd "$(dirname "$(readlink -f "$0")")/.."
CLEANUP=()
trap 'for c in "${CLEANUP[@]}"; do eval "$c"; done' EXIT

# One GPU, many users: hold the same lock sim-harness gates and dev/run_local.sh use, so a local Isaac run
# and this OSMO GPU workflow never fight over the 8 GB card. (Only meaningful when OSMO runs on THIS machine.)
if [ -n "$GPU_LOCK" ]; then
  exec 9>/tmp/sim-harness-gpu.lock
  echo "waiting for GPU lock /tmp/sim-harness-gpu.lock ..."
  flock -w 3600 9 || { echo "⚠️  GPU lock not acquired in 60 min"; exit 2; }
fi

# Local quick-start only: OSMO's S3 is LocalStack inside KIND, unreachable from the host. Open a private
# port-forward for the duration of this gate. On a production OSMO with real S3, leave OSMO_LOCAL_S3 unset.
if [ -n "${OSMO_LOCAL_S3:-}" ]; then
  PF_PORT=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')
  kubectl --context "${KUBE_CONTEXT:-kind-osmo}" port-forward -n osmo svc/localstack-s3 "$PF_PORT:4566" >/dev/null 2>&1 &
  CLEANUP+=("kill $! 2>/dev/null")
  export AWS_ENDPOINT_URL_S3="http://127.0.0.1:$PF_PORT" OSMO_S3_ADDRESSING_STYLE=path   # LocalStack needs path-style
fi

gh_out() { [ -n "${GITHUB_OUTPUT:-}" ] && echo "$1=$2" >>"$GITHUB_OUTPUT"; return 0; }
ts() { date +%H:%M:%S; }

# ---- 1. submit ------------------------------------------------------------------------------
echo "::group::osmo submit $WF_FILE"
SUBMIT_JSON=$(osmo workflow submit "$WF_FILE" -t json "${EXTRA[@]}" 2>&1)
rc=$?
echo "$SUBMIT_JSON"
echo "::endgroup::"
WF_ID=$(echo "$SUBMIT_JSON" | jq -r '.name // empty' 2>/dev/null)
if [ $rc -ne 0 ] || [ -z "$WF_ID" ]; then
  echo "❌ OSMO rejected the submission (infra/spec problem, not a test failure). Server says:"
  osmo workflow validate "$WF_FILE" "${EXTRA[@]}" 2>&1 | sed 's/^/   /' | head -20
  exit 2
fi
echo "Submitted OSMO workflow: $WF_ID   (UI: http://quick-start.osmo/workflows/$WF_ID)"
gh_out workflow_id "$WF_ID"
trap 'echo "cancelling $WF_ID"; osmo workflow cancel "$WF_ID" >/dev/null 2>&1; exit 130' INT TERM

# ---- 2. poll ----------------------------------------------------------------------------------
deadline=$(( $(date +%s) + TIMEOUT_MIN * 60 ))
last=""
while :; do
  STATUS=$(osmo workflow query "$WF_ID" -t json 2>/dev/null | jq -r '.status // "UNKNOWN"')
  [ "$STATUS" != "$last" ] && echo "$(ts)  $STATUS" && last="$STATUS"
  case "$STATUS" in
    COMPLETED|FAILED*) break ;;
  esac
  if [ "$(date +%s)" -gt "$deadline" ]; then
    echo "$(ts)  gate timeout after ${TIMEOUT_MIN}m, cancelling"
    osmo workflow cancel "$WF_ID" >/dev/null 2>&1
    STATUS="GATE_TIMEOUT"; break
  fi
  sleep 10
done
gh_out status "$STATUS"

# ---- 3. evidence: per-task status, lead log, outputs ------------------------------------------
echo "::group::task summary"
osmo workflow query "$WF_ID" -t json | jq -r '.groups[]?.tasks[]? | "\(.name)\t\(.status)\t\(.exit_code // "-")"' 2>/dev/null \
  | column -t || osmo workflow query "$WF_ID"
echo "::endgroup::"

if [ -n "$LEAD" ]; then
  echo "----- $LEAD log (last 200 lines) -----"
  osmo workflow logs "$WF_ID" --task "$LEAD" -n 200 2>&1 || true
  echo "--------------------------------------"
fi

VERDICT_FOUND=0
if [ -n "$OUT" ]; then
  mkdir -p "$OUT"
  if osmo data download "s3://osmo/sil/$WF_ID/" "$OUT" >/dev/null 2>&1; then
    echo "Outputs downloaded to $OUT:"
    find "$OUT" -maxdepth 3 -type f | sed 's/^/  /' | head -40
    [ -n "$(find "$OUT" -name metrics.json -print -quit)" ] && VERDICT_FOUND=1
  else
    echo "(no outputs at s3://osmo/sil/$WF_ID/)"
  fi
  gh_out out_dir "$OUT"
fi

# ---- 4. verdict ---------------------------------------------------------------------------------
if [ "$STATUS" = "COMPLETED" ]; then
  echo "✅ OSMO gate PASSED ($WF_ID)"
  exit 0
elif [ "$VERDICT_FOUND" = 1 ]; then
  echo "❌ OSMO gate FAILED: SIL checks failed ($WF_ID, $STATUS)"
  exit 1
elif [ -z "$OUT" ] && [ "$STATUS" = "FAILED" ]; then
  echo "❌ OSMO gate FAILED ($WF_ID, $STATUS)"
  exit 1
else
  echo "⚠️  OSMO gate INFRA ERROR: $STATUS and no verdict written ($WF_ID)"
  exit 2
fi
