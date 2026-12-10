#!/usr/bin/env bash
# Virtual Ethernet Switch (br-tmr) + 3 isolated Pixhawk Network Namespaces
# Topologia:
#   br-tmr (192.168.0.1/24 no host — switch Ethernet + sniffer passivo)
#     ├── veth-tmr0 <-> eth0 em px4_ns0 (192.168.0.10/24, bcast 192.168.0.255)
#     ├── veth-tmr1 <-> eth0 em px4_ns1 (192.168.0.11/24, bcast 192.168.0.255)
#     └── veth-tmr2 <-> eth0 em px4_ns2 (192.168.0.12/24, bcast 192.168.0.255)
set -euo pipefail

BRIDGE="br-tmr"
HOST_IP="192.168.0.1/24"

cmd="${1:-help}"
shift || true

up_net() {
    local delay_ms="${1:-1}"
    local jitter_ms="${2:-0.5}"
    local loss_pct="${3:-0}"

    down_net >/dev/null 2>&1 || true

    ip link add "${BRIDGE}" type bridge
    ip addr add "${HOST_IP}" dev "${BRIDGE}"
    ip link set "${BRIDGE}" up

    for i in 0 1 2; do
        local ns="px4_ns${i}"
        local veth_host="veth-tmr${i}"
        local veth_peer="eth0"
        local ip_addr="192.168.0.$((10 + i))/24"

        ip netns add "${ns}"
        ip link add "${veth_host}" type veth peer name "${veth_peer}" netns "${ns}"
        ip link set "${veth_host}" master "${BRIDGE}"
        ip link set "${veth_host}" up

        ip netns exec "${ns}" ip link set lo up
        ip netns exec "${ns}" ip addr add "${ip_addr}" broadcast 192.168.0.255 dev "${veth_peer}"
        ip netns exec "${ns}" ip link set "${veth_peer}" up
        ip netns exec "${ns}" ip route add default via 192.168.0.1 dev "${veth_peer}" || true

        if [[ "${delay_ms}" != "0" || "${loss_pct}" != "0" ]]; then
            tc qdisc replace dev "${veth_host}" root netem delay "${delay_ms}ms" "${jitter_ms}ms" loss "${loss_pct}%"
        fi
    done

    echo "[tmr_net] Switch '${BRIDGE}' (192.168.0.1/24) + px4_ns{0,1,2} prontos (delay=${delay_ms}ms ±${jitter_ms}ms, loss=${loss_pct}%)."
}

down_net() {
    for i in 0 1 2; do
        ip link del "veth-tmr${i}" 2>/dev/null || true
        ip netns del "px4_ns${i}" 2>/dev/null || true
    done
    ip link set "${BRIDGE}" down 2>/dev/null || true
    ip link del "${BRIDGE}" 2>/dev/null || true
}

cut_link() {
    local idx="$1"
    ip link set "veth-tmr${idx}" down
    echo "[tmr_net] Cabo Ethernet da PX4 #${idx} DESCONECTADO (veth-tmr${idx} DOWN)."
}

replug_link() {
    local idx="$1"
    ip link set "veth-tmr${idx}" up
    echo "[tmr_net] Cabo Ethernet da PX4 #${idx} RECONECTADO (veth-tmr${idx} UP)."
}

set_netem() {
    local idx="$1"
    local delay_ms="${2:-1}"
    local jitter_ms="${3:-0.5}"
    local loss_pct="${4:-0}"
    tc qdisc replace dev "veth-tmr${idx}" root netem delay "${delay_ms}ms" "${jitter_ms}ms" loss "${loss_pct}%"
    echo "[tmr_net] netem PX4 #${idx}: delay=${delay_ms}ms ±${jitter_ms}ms loss=${loss_pct}%."
}

clear_netem() {
    local idx="$1"
    tc qdisc del dev "veth-tmr${idx}" root 2>/dev/null || true
    echo "[tmr_net] netem PX4 #${idx} removido."
}

status_net() {
    echo "=== Bridge ${BRIDGE} ==="
    ip -br addr show dev "${BRIDGE}" 2>/dev/null || echo "(não criada)"
    for i in 0 1 2; do
        echo "=== PX4 #${i} (px4_ns${i}) ==="
        ip -br link show dev "veth-tmr${i}" 2>/dev/null || echo "(veth ausente)"
        tc qdisc show dev "veth-tmr${i}" 2>/dev/null || true
        ip netns exec "px4_ns${i}" ip -br addr show dev eth0 2>/dev/null || true
    done
}

case "${cmd}" in
    up)          up_net "$@" ;;
    down)        down_net ;;
    cut)         cut_link "$@" ;;
    replug)      replug_link "$@" ;;
    netem)       set_netem "$@" ;;
    clear-netem) clear_netem "$@" ;;
    status)      status_net ;;
    *)
        echo "Uso: $0 {up [delay_ms jitter_ms loss_pct]|down|cut <0|1|2>|replug <0|1|2>|netem <id> <delay> <jitter> <loss>|clear-netem <id>|status}"
        exit 1
        ;;
esac
