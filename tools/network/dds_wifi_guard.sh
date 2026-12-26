#!/bin/bash
# dds_wifi_guard -- a slow Wi-Fi viewer must never stall the rover's publishers.
#
# Why: every DDS participant sends through ONE UDP socket. When a laptop on
# Wi-Fi subscribes to something big (RViz showing the raw ZED image, ~55 MB/s),
# the Wi-Fi TX queue (fq_codel, 32 MB) fills, the socket send buffer (212 KB)
# fills, and sendmsg() BLOCKS - for every topic of that process, odometry and
# TF included. Seen 2026-09-30: the ZED node froze, Nav2 lost odom.
#
# Fix (idempotent, re-run safe):
#   1. socket send buffers 4 MB by default (the Wi-Fi backlog can't fill them)
#   2. Wi-Fi queues capped at 512 KB: overflow is DROPPED at once (the viewer
#      loses frames) instead of queued; fq_codel still keeps SSH etc. snappy.
#
#   sudo tools/network/dds_wifi_guard.sh            # apply now (until reboot)
#   sudo tools/network/dds_wifi_guard.sh --install  # + at every boot / Wi-Fi up
#   sudo tools/network/dds_wifi_guard.sh --remove   # undo the install + defaults
set -u
MEM=${DDS_WIFI_QUEUE_MEM:-512kb}
SELF=$(readlink -f "$0")

if [ "${1:-}" = "--remove" ]; then
  systemctl disable --now dds-wifi-guard.service 2>/dev/null
  rm -f /etc/systemd/system/dds-wifi-guard.service /usr/local/sbin/dds_wifi_guard \
        /etc/sysctl.d/61-dds-send-buffers.conf /etc/NetworkManager/dispatcher.d/90-dds-wifi-guard
  systemctl daemon-reload
  for dev in /sys/class/net/*; do
    [ -d "$dev/wireless" ] && tc qdisc del dev "${dev##*/}" root 2>/dev/null
  done
  sysctl -q --system
  echo "dds_wifi_guard removed (kernel default queues restored)"
  exit 0
fi

if [ "${1:-}" = "--install" ]; then
  install -m 0755 "$SELF" /usr/local/sbin/dds_wifi_guard
  cat > /etc/sysctl.d/61-dds-send-buffers.conf <<'C'
# ARCh rover: large UDP send buffers so a slow Wi-Fi DDS reader cannot block
# publishers (see /usr/local/sbin/dds_wifi_guard)
net.core.wmem_default=4194304
net.core.wmem_max=16777216
C
  cat > /etc/systemd/system/dds-wifi-guard.service <<'C'
[Unit]
Description=ARCh rover: keep Wi-Fi DDS viewers from stalling publishers
After=network-online.target
Wants=network-online.target
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/dds_wifi_guard
RemainAfterExit=yes
[Install]
WantedBy=multi-user.target
C
  if [ -d /etc/NetworkManager/dispatcher.d ]; then
    cat > /etc/NetworkManager/dispatcher.d/90-dds-wifi-guard <<'C'
#!/bin/sh
# re-apply the Wi-Fi queue cap whenever a Wi-Fi link comes up
[ "$2" = "up" ] && [ -d "/sys/class/net/$1/wireless" ] && /usr/local/sbin/dds_wifi_guard >/dev/null 2>&1
exit 0
C
    chmod 0755 /etc/NetworkManager/dispatcher.d/90-dds-wifi-guard
  fi
  systemctl daemon-reload
  systemctl enable dds-wifi-guard.service
  exec /usr/local/sbin/dds_wifi_guard
fi

sysctl -q -w net.core.wmem_max=16777216 net.core.wmem_default=4194304
for dev in /sys/class/net/*; do
  [ -d "$dev/wireless" ] || continue
  d=${dev##*/}
  n=$(ls -d "$dev"/queues/tx-* 2>/dev/null | wc -l)
  if [ "$n" -gt 1 ]; then
    tc qdisc replace dev "$d" root handle 1: mq
    for i in $(seq 1 "$n"); do
      tc qdisc replace dev "$d" parent "1:$(printf %x "$i")" fq_codel memory_limit "$MEM"
    done
  else
    tc qdisc replace dev "$d" root fq_codel memory_limit "$MEM"
  fi
  echo "dds_wifi_guard: $d queues capped at $MEM, wmem_default $(sysctl -n net.core.wmem_default)"
done
