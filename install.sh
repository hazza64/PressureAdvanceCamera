#!/usr/bin/env bash
# pa_nc installer — nozzle-camera pressure advance calibration
# crowsnest-style: curl -fsSL <raw>/install.sh | bash
set -euo pipefail

REPO_URL="${PA_NC_REPO:-https://github.com/hazza64/PressureAdvanceCamera.git}"
REPO_BRANCH="${PA_NC_BRANCH:-pa-nc}"
INSTALL_DIR="${PA_NC_DIR:-$HOME/pacnc}"
CONFIG_DIR="${KLIPPER_CONFIG_DIR:-$HOME/printer_data/config}"
MOONRAKER_URL="${PA_NC_MOONRAKER:-http://127.0.0.1}"
CAMERA_URL="${PA_NC_CAMERA:-http://127.0.0.1:8081/?action=snapshot}"
OVERLAY=1
OVERLAY_PORT=8082

say()  { printf '\n\033[1;36m==>\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m  !\033[0m %s\n' "$*"; }
die()  { printf '\033[1;31m  x\033[0m %s\n' "$*" >&2; exit 1; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dir)         INSTALL_DIR="$2"; shift 2 ;;
    --config-dir)  CONFIG_DIR="$2"; shift 2 ;;
    --moonraker-url) MOONRAKER_URL="$2"; shift 2 ;;
    --camera-url)  CAMERA_URL="$2"; shift 2 ;;
    --no-overlay)  OVERLAY=0; shift ;;
    *)             die "unknown option: $1" ;;
  esac
done

say "pa_nc installer"
echo "  install dir : $INSTALL_DIR"
echo "  klipper cfg : $CONFIG_DIR"
echo "  moonraker   : $MOONRAKER_URL"
echo "  camera      : $CAMERA_URL"
echo "  overlay     : $([ "$OVERLAY" = 1 ] && echo "yes (:$OVERLAY_PORT)" || echo skipped)"

command -v python3 >/dev/null || die "python3 not found"
python3 -m venv --help >/dev/null 2>&1 || die "python3-venv not installed (sudo apt install python3-venv)"
command -v git >/dev/null || die "git not found"

# --- 1. code ---------------------------------------------------------------
say "Fetching code"
if [ -d "$INSTALL_DIR/.git" ]; then
  git -C "$INSTALL_DIR" fetch origin "$REPO_BRANCH" && git -C "$INSTALL_DIR" checkout "$REPO_BRANCH" && git -C "$INSTALL_DIR" reset --hard "origin/$REPO_BRANCH"
elif [ -e "$INSTALL_DIR" ]; then
  BAK="${INSTALL_DIR}.bak-$(date +%Y%m%d%H%M)"
  warn "$INSTALL_DIR exists and is not a git repo — moving to $BAK"
  mv "$INSTALL_DIR" "$BAK"
  git clone --depth 1 -b "$REPO_BRANCH" "$REPO_URL" "$INSTALL_DIR"
else
  git clone --depth 1 -b "$REPO_BRANCH" "$REPO_URL" "$INSTALL_DIR"
fi

# --- 2. venv ---------------------------------------------------------------
say "Python environment"
[ -d "$INSTALL_DIR/.venv" ] || python3 -m venv "$INSTALL_DIR/.venv"
"$INSTALL_DIR/.venv/bin/pip" install -q --upgrade pip
"$INSTALL_DIR/.venv/bin/pip" install -q -r "$INSTALL_DIR/requirements.txt"
echo "  deps ok"

# --- 3. config -------------------------------------------------------------
say "Configuration"
CONF="$INSTALL_DIR/conf/pa_nc.conf"
if [ ! -f "$CONF" ]; then
  sed -e "s|^moonraker_url:.*|moonraker_url: $MOONRAKER_URL|" \
      -e "s|^snapshot_url:.*|snapshot_url: $CAMERA_URL|" \
      "$INSTALL_DIR/conf/pa_nc.conf.example" > "$CONF"
  echo "  wrote $CONF (edit the MEASURE-marked values after camera calibration)"
else
  warn "$CONF exists — left untouched"
fi

# --- 4. Klipper macro + shell command extension ----------------------------
say "Klipper macro"
[ -d "$CONFIG_DIR" ] || die "klipper config dir $CONFIG_DIR not found (use --config-dir)"
MRCONF="$CONFIG_DIR/moonraker.conf"
[ -f "$MRCONF" ] || MRCONF="$CONFIG_DIR/moonraker.cfg"
if [ -d "$HOME/klipper-config-helper" ]; then
  cp "$INSTALL_DIR/macros/pa_nc_ch.cfg" "$CONFIG_DIR/pa_nc.cfg"
  echo "  installed klipper-config-helper variant (SHELL_SCRIPT)"
else
  KLIPPER_DIR="${KLIPPER_DIR:-$HOME/klipper}"
  EXT="$KLIPPER_DIR/klippy/extras/gcode_shell_command.py"
  if [ ! -f "$EXT" ]; then
    curl -fsSL -o "$EXT" \
      https://raw.githubusercontent.com/dw-0/kiauh/master/kiauh/extensions/gcode_shell_cmd/assets/gcode_shell_command.py \
      && echo "  installed gcode_shell_command Klipper extension (by Arksine)" \
      || warn "could not fetch gcode_shell_command.py — install it via KIAUH (Advanced > Shell Command)"
  fi
  sed "s|^command: .*|command: $INSTALL_DIR/run.sh|" "$INSTALL_DIR/macros/pa_nc.cfg" > "$CONFIG_DIR/pa_nc.cfg"
  echo "  installed macro + [gcode_shell_command pa_nc_calibrate]"
fi
PCFG="$CONFIG_DIR/printer.cfg"
if ! grep -q "^\[include pa_nc.cfg\]" "$PCFG"; then
  cp "$PCFG" "$PCFG.bak-pa_nc"
  printf '\n[include pa_nc.cfg]\n' >> "$PCFG"
  echo "  added include to printer.cfg (backup: printer.cfg.bak-pa_nc)"
fi

# --- 5. overlay service ----------------------------------------------------
if [ "$OVERLAY" = 1 ]; then
  say "Overlay service (pa-overlay)"
  UNIT=/etc/systemd/system/pa-overlay.service
  sudo tee "$UNIT" >/dev/null <<EOF
[Unit]
Description=pa_nc nozzle-cam measurement overlay (MJPEG :$OVERLAY_PORT)
After=network-online.target crowsnest.service
Wants=network-online.target

[Service]
Type=simple
User=$USER
WorkingDirectory=$INSTALL_DIR
ExecStart=$INSTALL_DIR/.venv/bin/python overlay_stream.py --conf conf/pa_nc.conf
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable --now pa-overlay
  echo "  overlay: http://$(hostname -I | awk '{print $1}'):$OVERLAY_PORT"
fi

# --- 6. Mainsail update panel ----------------------------------------------
say "Update manager"
if [ -f "$MRCONF" ] && ! grep -q "\[update_manager pa_nc\]" "$MRCONF"; then
  cp "$MRCONF" "$MRCONF.bak-pa_nc-upd"
  cat >> "$MRCONF" <<EOF

[update_manager pa_nc]
type: git_repo
path: $INSTALL_DIR
origin: $REPO_URL
primary_branch: $REPO_BRANCH
managed_services: klipper
EOF
  echo "  added pa_nc to Mainsail update panel (restart moonraker to pick up)"
fi

# --- 7. CLI ----------------------------------------------------------------
say "CLI"
sudo ln -sf "$INSTALL_DIR/run.sh" /usr/local/bin/pa_nc 2>/dev/null \
  && echo "  'pa_nc' command installed" || warn "could not symlink /usr/local/bin/pa_nc (permissions)"

say "Done. Next steps"
cat <<EOF
  1. Restart Klipper so the PA_NC macro loads (Firmware Restart / restart klipper).
  2. One-time camera calibration: see README "One-time camera calibration"
     (tests/xsweep.py helps measure px_per_mm and offsets).
  3. Print a test pattern:  PA_NC APPLY=0
  4. Full calibration:      PA_NC
EOF
