#!/usr/bin/env bash
# Scan tracked files for secrets, private paths/addresses and absolute URLs.
# Matches value shapes, not keywords, so docs that mention "tokens" pass.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

fail=0
self="tools/privacy_check.sh"
# Cargo.lock holds the standard crates.io registry source string; allow it only there.
files=$(git ls-files | grep -v -x -e "$self" || true)
[ -z "$files" ] && { echo "no tracked files"; exit 0; }

check() {
  local label="$1" pattern="$2" exclude="${3:-}"
  local list=() f hits rc
  while IFS= read -r f; do
    [ -n "$exclude" ] && [ "$f" = "$exclude" ] && continue
    list+=("$f")
  done <<< "$files"
  rc=0
  hits=$(grep -nIE -e "$pattern" -- "${list[@]}") || rc=$?
  if [ "$rc" -ge 2 ]; then
    echo "ERROR [$label] grep exit $rc"
    fail=1
  elif [ -n "$hits" ]; then
    echo "FAIL [$label]"
    echo "$hits" | head -20
    fail=1
  fi
}

check "private key" '-----BEGIN [A-Z ]*PRIVATE KEY-----'
check "aws key" 'AKIA[0-9A-Z]{16}'
check "github token" 'gh[pousr]_[A-Za-z0-9]{30,}'
check "slack token" 'xox[abprs]-[A-Za-z0-9-]{10,}'
check "api key value" 'sk-[A-Za-z0-9_-]{20,}'
check "generic secret assignment" '(api[_-]?key|secret|passwd|password)[[:space:]]*[:=][[:space:]]*["'"'"'][^"'"'"']{8,}'
check "home path" '(/home/|/Users/|/root/|C:\\Users\\)[A-Za-z0-9._-]+'
check "private ipv4" '\b(10\.[0-9]{1,3}|192\.168|172\.(1[6-9]|2[0-9]|3[01]))\.[0-9]{1,3}\.[0-9]{1,3}\b'
check "loopback/lan host" '\b(127\.0\.0\.1|localhost:[0-9]+|[a-z0-9-]+\.(local|lan|internal))\b'
check "email address" '[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}'
check "absolute url" 'https?://' 'Cargo.lock'
# Cargo.lock: only the standard registry source string may appear.
if git ls-files --error-unmatch Cargo.lock >/dev/null 2>&1; then
  bad=$(grep -nE 'https?://' Cargo.lock | grep -v 'registry+https://github.com/rust-lang/crates.io-index' || true)
  if [ -n "$bad" ]; then echo "FAIL [Cargo.lock url]"; echo "$bad"; fail=1; fi
fi
# Leftover markers in source.
mapfile -t src < <(echo "$files" | grep -E '^(crates/|src/|index\.html|style\.css)' || true)
if [ "${#src[@]}" -gt 0 ]; then
  rc=0
  todo=$(grep -nIE -e '\b(TODO|FIXME|XXX|unimplemented!|todo!)' -- "${src[@]}") || rc=$?
  if [ "$rc" -ge 2 ]; then echo "ERROR [leftover markers] grep exit $rc"; fail=1; fi
  if [ -n "$todo" ]; then echo "FAIL [leftover markers]"; echo "$todo"; fail=1; fi
fi

if [ "$fail" -ne 0 ]; then
  echo "privacy check failed"
  exit 1
fi
echo "privacy check passed ($(echo "$files" | wc -l) files)"
