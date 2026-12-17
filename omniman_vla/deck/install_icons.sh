#!/usr/bin/env bash
# DECK: run once. Makes eight icons (menu + Desktop) that open a terminal each.
DIR="$(cd "$(dirname "$0")" && pwd)"
APPS="$HOME/.local/share/applications"; mkdir -p "$APPS" "$HOME/Desktop"
make() {  # file, name, script [args]
  cat > "$APPS/$1.desktop" <<D
[Desktop Entry]
Type=Application
Name=$2
Exec=konsole -e bash -i $DIR/loop.sh $DIR/$3 $4
Icon=utilities-terminal
Terminal=false
D
  chmod +x "$APPS/$1.desktop"; cp "$APPS/$1.desktop" "$HOME/Desktop/$1.desktop"
}
make omniman-robot "Robot" start_robot.sh robot
make omniman-nav "Navigation" start_robot.sh nav
make omniman-map  "Mapping" start_robot.sh map
make omniman-save "Save Map"            save_map.sh
make omniman-place "Save Place"         save_place.sh
make omniman-trip  "A Trip"            start_trip.sh a
make omniman-btrip "B Trip"            start_trip.sh b
make omniman-deck  "Deck" start_deck.sh
chmod +x "$DIR"/*.sh
echo "Icons installed. Add them to Steam via Add a Non-Steam Game if you want them in Game Mode."
