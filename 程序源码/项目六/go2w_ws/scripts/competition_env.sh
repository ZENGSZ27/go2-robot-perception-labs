#!/usr/bin/env bash
# Source this in a WSL terminal. Use build for offline builds or checks.

go2w_competition_env() {
    local mode="${1:-real}"
    local prefix="${GO2W_PREFIX:-$HOME/.local/share/go2w-field}"
    if [[ "$mode" != real && "$mode" != build ]]; then
        echo "Usage: source competition_env.sh [real|build]" >&2
        return 2
    fi

    source /opt/ros/humble/setup.bash || return
    if [[ ! -r "$prefix/competition/local_setup.bash" ]]; then
        echo "Build this delivery by running bash install_wsl2.sh." >&2
        return 1
    fi
    source "$prefix/underlay/local_setup.bash" || return
    source "$prefix/competition/local_setup.bash" || return
    export PYTHONPATH="$prefix/sdk-python${PYTHONPATH:+:$PYTHONPATH}"
    if [[ "$mode" == build ]]; then
        return
    fi

    GO2W_REAL_IFACE=$(ip -o -4 addr show up | awk '$4 ~ /^192\.168\.123\./ {print $2; exit}')
    if [[ -z "$GO2W_REAL_IFACE" ]]; then
        echo "No active 192.168.123.x interface in WSL. Connect Go2 EDU by Ethernet." >&2
        return 1
    fi
    if ! ip -o route show 224.0.0.0/4 dev "$GO2W_REAL_IFACE" | grep -q '^224\.0\.0\.0/4'; then
        sudo ip route replace 224.0.0.0/4 dev "$GO2W_REAL_IFACE" || return
    fi
    if (( $(sysctl -n net.core.rmem_max) < 4194304 )); then
        sudo sysctl -qw net.core.rmem_max=16777216 net.core.rmem_default=2097152 || return
    fi
    export GO2W_REAL_IFACE
    export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$GO2W_REAL_IFACE\"/></Interfaces><AllowMulticast>spdp</AllowMulticast><MaxMessageSize>65500B</MaxMessageSize></General><Internal><SocketReceiveBufferSize min=\"4MB\"/></Internal></Domain></CycloneDDS>"
}

go2w_competition_env "$@"
