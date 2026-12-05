#!/usr/bin/env bash
# Start the Aerionix demo listener automatically every time you log in to this computer.
#   tools/install_autostart.sh            # install
#   tools/install_autostart.sh remove     # uninstall
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
FILE="$HOME/.config/autostart/aerionix-demo-listener.desktop"
if [ "$1" = "remove" ]; then rm -f "$FILE"; echo "Autostart removed."; exit 0; fi
mkdir -p "$HOME/.config/autostart"
cat > "$FILE" <<DESK
[Desktop Entry]
Type=Application
Name=Aerionix demo listener
Comment=Starts the Aerionix Agro-Bot demo when a judge requests it
Exec=gnome-terminal --title="Aerionix demo listener" -- bash -c "$APP_DIR/tools/demo_listener.sh; exec bash"
X-GNOME-Autostart-enabled=true
DESK
echo "Installed: the listener will open in a terminal window each time you log in."
