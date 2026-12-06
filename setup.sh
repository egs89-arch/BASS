#!/bin/bash

set -e

# BASS Setup Script
# Run this once after cloning the repo to configure the systemd service

USERNAME=$(whoami)
HOME_DIR=$(eval echo ~$USERNAME)
REPO_DIR="$HOME_DIR/BASS"
BASS_SERVICE="/etc/systemd/system/bass.service"
MEDIAMTX_SERVICE="/etc/systemd/system/mediamtx.service"
RECORD_SERVICE="/etc/systemd/system/cam-record.service"
SUDOERS="/etc/sudoers.d/bass"
CONFIG="/boot/firmware/config.txt"
CMDLINE="/boot/firmware/cmdline.txt"

echo "==============================="
echo " BASS Setup"
echo " User: $USERNAME"
echo " Repo: $REPO_DIR"
echo "==============================="

# --- Preflight checks ---
if [ ! -f "$CONFIG" ]; then
    echo "ERROR: $CONFIG not found. Are you on a Pi?"
    exit 1
fi

if [ ! -d "$REPO_DIR" ]; then
    echo "ERROR: $REPO_DIR not found. Clone the repo first."
    exit 1
fi

# --- Backup boot config before touching it ---
echo "[0/9] Backing up $CONFIG..."
sudo cp "$CONFIG" "${CONFIG}.bak.$(date +%Y%m%d_%H%M%S)"
echo "  Backup saved as ${CONFIG}.bak.*"

# --- Install packages (a fresh flash has none of these) ---
echo "[1/9] Installing packages..."
sudo apt-get update
sudo apt-get install -y ffmpeg i2c-tools rpicam-apps python3-flask python3-pip python3-serial
# The services run the system python3 as $USERNAME, so install to that user's site-packages
pip3 install --user --break-system-packages \
    adafruit-blinka adafruit-circuitpython-pca9685 adafruit-circuitpython-motor adafruit-circuitpython-ina219 \
    adafruit-circuitpython-ads1x15
echo "  Packages installed"

# --- Camera: libcamera stack (rpicam-vid); the legacy v4l2 stack is gone on Bookworm and later ---
echo "[2/9] Checking camera config..."
if grep -q '^camera_auto_detect=0' "$CONFIG"; then
    sudo sed -i 's/^camera_auto_detect=0/camera_auto_detect=1/' "$CONFIG"
    echo "  Set camera_auto_detect=1"
fi
# start_x / gpu_mem=128 were for the legacy stack; on a 512 MB Zero 2 W gpu_mem only takes RAM away
sudo sed -i '/^start_x=1$/d; /^gpu_mem=128$/d' "$CONFIG"

# --- Enable I2C, and the UART on GPIO14/15 (pins 8/10) for the ultrasonic sensor ---
echo "[3/9] Enabling I2C and UART..."
sudo raspi-config nonint do_i2c 0
echo "  I2C enabled"
# Same edits as raspi-config's "serial port on, login shell over serial off"
if ! grep -qx 'enable_uart=1' "$CONFIG"; then
    sudo sed -i '/^enable_uart=/d' "$CONFIG"
    echo 'enable_uart=1' | sudo tee -a "$CONFIG" > /dev/null
fi
sudo sed -i -e 's/console=serial0,[0-9]* //' -e 's/console=ttyAMA0,[0-9]* //' "$CMDLINE"
echo "  UART enabled on /dev/serial0 (serial console off)"

# --- Write BASS web app service ---
echo "[4/9] Configuring BASS web app service..."
sudo bash -c "cat > $BASS_SERVICE" << EOF
[Unit]
Description=BASS Web App
After=network.target mediamtx.service

[Service]
ExecStartPre=/bin/sleep 5
ExecStart=/usr/bin/python3 $REPO_DIR/my_app.py
WorkingDirectory=$REPO_DIR
Restart=always
RestartSec=5
User=$USERNAME

[Install]
WantedBy=multi-user.target
EOF
echo "  Written: $BASS_SERVICE"

# --- Write MediaMTX service ---
echo "[5/9] Configuring MediaMTX camera stream service..."
sudo bash -c "cat > $MEDIAMTX_SERVICE" << EOF
[Unit]
Description=MediaMTX Camera Stream
After=network.target

[Service]
ExecStart=$REPO_DIR/mediamtx $REPO_DIR/mediamtx.yml
WorkingDirectory=$REPO_DIR
Restart=always
RestartSec=3
User=$USERNAME

[Install]
WantedBy=multi-user.target
EOF
echo "  Written: $MEDIAMTX_SERVICE"

# --- Write recording service (started/stopped by the GUI's Record buttons, not at boot) ---
echo "[6/9] Configuring camera recording service..."
mkdir -p "$REPO_DIR/recordings"
# %% is systemd's escape for a literal %, so ffmpeg receives cam_%Y%m%d_%H%M%S.mkv
sudo bash -c "cat > $RECORD_SERVICE" << EOF
[Unit]
Description=Record RTSP cam to rolling files
After=mediamtx.service

[Service]
ExecStart=/usr/bin/ffmpeg -rtsp_transport tcp -i rtsp://127.0.0.1:8554/cam -c copy -f segment -segment_time 300 -reset_timestamps 1 -strftime 1 $REPO_DIR/recordings/cam_%%Y%%m%%d_%%H%%M%%S.mkv
WorkingDirectory=$REPO_DIR
User=$USERNAME
EOF
echo "  Written: $RECORD_SERVICE"

# --- Let the web GUI's buttons run their fixed commands without a password (see my_app.py) ---
# Only these exact command lines are allowed; the GUI calls them as "sudo -n ...".
echo "[7/9] Allowing the web GUI's system buttons (sudoers)..."
SYSTEMCTL=$(command -v systemctl)
JOURNALCTL=$(command -v journalctl)
SUDOERS_TMP=$(mktemp)
cat > "$SUDOERS_TMP" << EOF
# Written by BASS setup.sh: the commands the web GUI's buttons run (my_app.py)
Cmnd_Alias BASS_GUI = $SYSTEMCTL start cam-record, $SYSTEMCTL stop cam-record, \\
    $SYSTEMCTL restart mediamtx, $SYSTEMCTL restart bass, \\
    $SYSTEMCTL reboot, $SYSTEMCTL poweroff, \\
    $JOURNALCTL -u bass -n 80 --no-pager, \\
    $JOURNALCTL -u mediamtx -n 80 --no-pager, \\
    $JOURNALCTL -u cam-record -n 80 --no-pager
$USERNAME ALL=(root) NOPASSWD: BASS_GUI
EOF
if sudo visudo -cf "$SUDOERS_TMP" > /dev/null; then
    sudo install -m 0440 -o root -g root "$SUDOERS_TMP" "$SUDOERS"
    echo "  Written: $SUDOERS"
else
    echo "  WARNING: sudoers check failed; $SUDOERS not written, so the GUI's system buttons may not work"
fi
rm -f "$SUDOERS_TMP"

# --- Camera script permissions ---
echo "[8/9] Setting camera script permissions and updating paths..."
if [ -f "$REPO_DIR/start-camera.sh" ]; then
    chmod +x "$REPO_DIR/start-camera.sh"
    echo "  start-camera.sh made executable"
else
    echo "  WARNING: start-camera.sh not found in $REPO_DIR"
fi

if [ -f "$REPO_DIR/mediamtx.yml" ]; then
    sed -i "s|runOnInit:.*start-camera.sh|runOnInit: $REPO_DIR/start-camera.sh|" "$REPO_DIR/mediamtx.yml"
    echo "  mediamtx.yml path updated"
else
    echo "  WARNING: mediamtx.yml not found in $REPO_DIR"
fi

# --- Enable and start services ---
echo "[9/9] Enabling and starting services..."
sudo systemctl daemon-reload
sudo systemctl enable mediamtx
sudo systemctl enable bass
sudo systemctl start mediamtx
sleep 2
sudo systemctl start bass

echo ""
echo "==============================="
echo " Setup complete!"
echo " Web GUI:    http://$(hostname -I | awk '{print $1}'):5051"
echo " Cam stream: http://$(hostname -I | awk '{print $1}'):8889"
echo ""
echo " Service status:"
sudo systemctl is-active mediamtx && echo "  mediamtx: running" || echo "  mediamtx: FAILED"
sudo systemctl is-active bass && echo "  bass:     running" || echo "  bass:     FAILED"
echo ""
echo " A reboot is recommended for camera changes to take effect."
read -p " Reboot now? (y/N): " CONFIRM
if [[ "$CONFIRM" =~ ^[Yy]$ ]]; then
    echo " Rebooting..."
    sudo reboot
else
    echo " Skipping reboot. Run 'sudo reboot' when ready."
fi