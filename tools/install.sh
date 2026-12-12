#!/bin/bash
# Install the P3 link on the printer host: Moonraker component (symlink) and the Klipper macros.
# usage: tools/install.sh [--uninstall]   (as the user running Klipper / Moonraker, e.g. pi)
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
MOONRAKER="${MOONRAKER:-$HOME/moonraker}"
CONFIG="${CONFIG:-$HOME/printer_data/config}"
COMP="$MOONRAKER/moonraker/components/p3_link"
if [ "$1" = "--uninstall" ]; then
    rm -f "$COMP"
    echo "removed $COMP (remove [p3_link] from moonraker.conf and the include of p3_host.cfg yourself)"
    exit 0
fi
[ -d "$MOONRAKER/moonraker/components" ] || { echo "Moonraker not found at $MOONRAKER (set MOONRAKER=...)"; exit 1; }
ln -sfn "$REPO/moonraker/components/p3_link" "$COMP"
grep -qxF 'moonraker/components/p3_link' "$MOONRAKER/.git/info/exclude" 2>/dev/null || \
    echo 'moonraker/components/p3_link' >> "$MOONRAKER/.git/info/exclude"
ln -sf "$REPO/config/p3_host.cfg" "$CONFIG/p3_host.cfg"
echo "linked $COMP and $CONFIG/p3_host.cfg"
echo "next: add [p3_link] (host: p3.local) to moonraker.conf, [include p3_host.cfg] to printer.cfg,"
echo "      SPLICER_PRINT_START / SPLICER_PRINT_END to the slicer start / end G-code, restart Moonraker and Klipper"
