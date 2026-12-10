#!/usr/bin/env bash
# --novnc serves the browser client and translates WebSocket frames to VNC.
set -eu
novnc=false
if [[ ${1:-} == --novnc ]]; then
    novnc=true
    shift
fi
if (( $# < 1 || $# > 3 )); then
    echo "usage: $0 [--novnc] AUTOWARE_CONTAINER [BACKEND_PORT [HOST_PORT]]" >&2
    exit 2
fi
target=$1
if (( $# == 1 )) && ! "$novnc"; then
    exec docker exec "$target" ss -lntp
fi
backend=${2:-5901}
host_port=${3:-8080}
for port in "$backend" "$host_port"; do
    if ! [[ $port =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        echo "invalid port: $port" >&2
        exit 2
    fi
done
# Use the existing bridge. A container on Docker's default bridge needs the
# backend's IP because name-based discovery is available on custom bridges.
networks=$(docker inspect --type container --format '{{range $name, $net := .NetworkSettings.Networks}}{{println $name $net.IPAddress}}{{end}}' "$target")
while read -r network ip; do
    [[ -n $network && -n $ip ]] || continue
    driver=$(docker network inspect --format '{{.Driver}}' "$network")
    [[ $driver == bridge ]] || continue
    if docker exec "$target" python3 -c 'import socket, sys; socket.create_connection((sys.argv[1], int(sys.argv[2])), timeout=2).close()' "$ip" "$backend"; then
        if "$novnc"; then
            image=$(docker inspect --type container --format '{{.Image}}' "$target")
            if ! docker run --rm --network none --entrypoint sh "$image" -c \
                'command -v websockify >/dev/null && test -r /usr/share/novnc/vnc.html'; then
                image=track1-novnc:local
                if ! docker image inspect "$image" >/dev/null 2>&1; then
                    docker build -t "$image" - <<'DOCKERFILE'
FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends novnc websockify && rm -rf /var/lib/apt/lists/*
DOCKERFILE
                fi
            fi
            echo "noVNC: http://127.0.0.1:$host_port/vnc.html?autoconnect=1&resize=remote"
            exec docker run --rm --init --network "$network" -p "127.0.0.1:$host_port:18080" \
                --entrypoint websockify "$image" --web=/usr/share/novnc 18080 "$ip:$backend"
        fi
        # Foreground and --rm: Ctrl-C stops just the relay. Paths, handshake,
        # WebSocket frames and TLS pass through byte-for-byte.
        exec docker run --rm --network "$network" -p "127.0.0.1:$host_port:18080" \
            alpine/socat TCP-LISTEN:18080,reuseaddr,fork "TCP:$ip:$backend"
    fi
done <<< "$networks"
echo "Port $backend must listen on an Autoware bridge interface. Check docker exec $target ss -lntp." >&2
exit 1
