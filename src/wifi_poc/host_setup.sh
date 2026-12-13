#!/bin/bash
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Uruchom przez sudo: sudo $0" >&2
    exit 1
fi

EXT_MAC="${EXT_MAC:-f8:d1:11:1b:2f:07}"   # MAC karty TP-Link TL-WN722N (AR9271)
EXT_DRIVER="ath9k_htc"

EXT_IF=""
for d in /sys/class/net/*; do
    drv=$(basename "$(readlink -f "$d/device/driver" 2>/dev/null)" 2>/dev/null || true)
    if [ "$drv" = "$EXT_DRIVER" ]; then EXT_IF=$(basename "$d"); fi
done
echo "[INFO] Karta zewnętrzna ($EXT_DRIVER): ${EXT_IF:-NIE ZNALEZIONO}"

cat > /etc/NetworkManager/conf.d/unmanaged-wlan1.conf <<CONF
[keyfile]
unmanaged-devices=mac:${EXT_MAC}
CONF
systemctl reload NetworkManager || systemctl restart NetworkManager
echo "[OK] NetworkManager: karta ${EXT_MAC} unmanaged"

cat > /etc/sysctl.d/99-wifi-buffers.conf <<CONF
net.core.rmem_max = 16777216
net.core.wmem_max = 16777216
net.core.rmem_default = 262144
net.core.wmem_default = 262144
net.core.netdev_max_backlog = 5000
CONF
sysctl --system >/dev/null
echo "[OK] sysctl: rmem_max=$(sysctl -n net.core.rmem_max) rmem_default=$(sysctl -n net.core.rmem_default)"

apt-get install -y --no-install-recommends iw libcap2-bin iproute2 python3-numpy python3-scipy >/dev/null
IW_BIN=$(readlink -f "$(command -v iw)")
setcap cap_net_admin+ep "$IW_BIN"
echo "[OK] $(getcap "$IW_BIN")  (iw scan bez sudo; po aktualizacji pakietu iw uruchom skrypt ponownie)"

IP_BIN=$(command -v ip)
cat > /etc/udev/rules.d/70-wifi-scanner-up.rules <<RULE
ACTION=="add", SUBSYSTEM=="net", ATTR{address}=="${EXT_MAC}", RUN+="${IP_BIN} link set %k up"
RULE
udevadm control --reload-rules
echo "[OK] udev: karta ${EXT_MAC} podnoszona automatycznie po podłączeniu"

rfkill unblock wifi || true
if [ -n "$EXT_IF" ]; then
    sleep 1
    ip link set "$EXT_IF" up && echo "[OK] $EXT_IF up"
    nmcli -t dev status | grep "^$EXT_IF:" || true
fi
echo "[DONE] Konfiguracja hosta zakończona."
