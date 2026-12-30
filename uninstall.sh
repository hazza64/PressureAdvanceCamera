#!/usr/bin/env bash
# pa_nc uninstaller
set -euo pipefail
INSTALL_DIR="${PA_NC_DIR:-$HOME/pacnc}"
CONFIG_DIR="${KLIPPER_CONFIG_DIR:-$HOME/printer_data/config}"

say() { printf '\n\033[1;36m==>\033[0m %s\n' "$*"; }

if [ -f /etc/systemd/system/pa-overlay.service ] && \
   grep -q "WorkingDirectory=$INSTALL_DIR" /etc/systemd/system/pa-overlay.service; then
  say "Removing overlay service"
  sudo systemctl disable --now pa-overlay || true
  sudo rm -f /etc/systemd/system/pa-overlay.service
  sudo systemctl daemon-reload
fi

say "Removing Klipper wiring"
rm -f "$CONFIG_DIR/pa_nc.cfg"
if [ -f "$CONFIG_DIR/printer.cfg" ]; then
  sed -i '/^\[include pa_nc.cfg\]/d' "$CONFIG_DIR/printer.cfg"
fi
for MR in "$CONFIG_DIR/moonraker.conf" "$CONFIG_DIR/moonraker.cfg"; do
  [ -f "$MR" ] && sed -i '/\[shell_command pa_nc_calibrate\]/,+2d' "$MR" || true
done
sudo rm -f /usr/local/bin/pa_nc

if [ "${1:-}" = "--purge" ]; then
  say "Purging $INSTALL_DIR"
  rm -rf "$INSTALL_DIR"
else
  echo "  kept $INSTALL_DIR (re-run with --purge to delete)"
fi
echo "  restart klipper + moonraker to finish"
