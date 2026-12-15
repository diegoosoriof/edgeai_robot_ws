#!/usr/bin/env bash
# Authenticate once from a robot terminal. Only the wrapped command inherits
# the private connection. OpenSSH handles any password prompt directly.
set -euo pipefail
if (( $# < 2 )) || [[ ! $1 =~ ^([a-zA-Z0-9_][a-zA-Z0-9_.-]*@)?[a-zA-Z0-9_][a-zA-Z0-9_.-]*$ ]]; then
    echo "Usage: $0 USER@HOST COMMAND [ARGS...]" >&2
    echo "An SSH alias with a verified host key also works." >&2
    exit 2
fi
target=$1
shift
for tool in ssh mktemp rm rmdir "$1"; do
    command -v -- "$tool" >/dev/null || { echo "Missing local command: $tool" >&2; exit 1; }
done

directory=$(mktemp -d /tmp/edgeai-ssh.XXXXXXXX)
socket="$directory/control"
options=(-T -S "$socket" -o StrictHostKeyChecking=yes -o ConnectTimeout=8
         -o ClearAllForwardings=yes -o ForwardAgent=no -o ForwardX11=no)
close_edge_session() {
    if [[ -e "$socket" ]]; then
        ssh "${options[@]}" -o BatchMode=yes -O exit "$target" </dev/null >/dev/null 2>&1 || true
        rm -f -- "$socket"
    fi
    rmdir -- "$directory"
}
trap close_edge_session EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

ssh "${options[@]}" -o BatchMode=no -o ControlMaster=yes -o ControlPersist=no \
    -o ServerAliveInterval=20 -o ServerAliveCountMax=3 -fN "$target"
# If the master disappears, never open a second connection behind the operator.
ssh "${options[@]}" -o BatchMode=yes -o ControlMaster=no -o ProxyCommand=false "$target" '
    set -eu
    test -w "$HOME" || { echo "Team home is not writable on Edge" >&2; exit 1; }
    for tool in tar sha256sum cmp mktemp mv flock python3; do
        command -v "$tool" >/dev/null || { echo "Missing Edge command: $tool" >&2; exit 1; }
    done
'
export EDGE_SSH="$target" EDGEAI_SSH_TARGET="$target" EDGEAI_SSH_CONTROL="$socket"
"$@"
