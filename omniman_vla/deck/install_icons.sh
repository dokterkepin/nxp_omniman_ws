#!/usr/bin/env bash
# DECK: run once. Makes two icons (menu + Desktop) that open a terminal each.
DIR="$(cd "$(dirname "$0")" && pwd)"
APPS="$HOME/.local/share/applications"; mkdir -p "$APPS" "$HOME/Desktop"
make() {  # file, name, script
  cat > "$APPS/$1.desktop" <<D
[Desktop Entry]
Type=Application
Name=$2
Exec=konsole -e bash -i $DIR/loop.sh $DIR/$3
Icon=utilities-terminal
Terminal=false
D
  chmod +x "$APPS/$1.desktop"; cp "$APPS/$1.desktop" "$HOME/Desktop/$1.desktop"
}
make omniman-robot "Omniman Robot" start_robot.sh
make omniman-deck  "Omniman Deck"  start_deck.sh
chmod +x "$DIR"/*.sh
echo "Icons installed. Add them to Steam via Add a Non-Steam Game if you want them in Game Mode."
