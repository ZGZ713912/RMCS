#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if ! command -v setpriv >/dev/null; then
    echo "setpriv is required (install util-linux in the container)." >&2
    exit 1
fi
sudo install -o root -g root -m 0755 \
    "$repo_root/.script/template/rmcs-with-network" /usr/local/bin/rmcs-with-network
