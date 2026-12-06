# Remote Access

How to reach the robot PC and the lab PCs: SSH, files, headless GUI, the robot's own
hotspot (Steam Deck), OpenVPN from outside, and sharing a mouse with Barrier.

| I want to... | Go to |
|---|---|
| Drive the robot from the Steam Deck outdoors | [Robot hotspot](#robot-hotspot-steam-deck-link) |
| Reach the lab from home or eduroam | [OpenVPN](#remote-access-via-openvpn) |
| Log in without a password | [SSH keys](#passwordless-ssh-with-key-pairs) |
| Copy files between machines | [rsync](#copy-files-between-machines) |
| Run RViz on the headless robot PC | [Virtual display](#virtual-display-for-headless-ssh-sessions) |
| Share the laptop mouse with the big PC | [Barrier over VPN](#barrier-over-openvpn--ssh-tunnel) |

---

## IP addresses

| Network | Steam Deck | Robot (pion-mm1) | Gigabyte laptop |
|---|---|---|---|
| Robot hotspot | 10.42.0.1 | 10.42.0.87 | - |
| eduroam | 172.19.27.2 | 172.19.27.36 | 172.19.40.84 |
| Lab router | 192.168.50.28 | 192.168.50.151 | 192.168.50.81 |

eduroam and lab addresses come from DHCP, so they can change. Check with `ip -br addr`.

---

## Robot hotspot (Steam Deck link)

The robot PC makes its own Wi-Fi network. The Steam Deck joins it, so the two talk
directly with low latency, no router, and the robot always has the same IP.

```
Robot PC (10.42.0.87)  <--- Wi-Fi --->  Steam Deck (10.42.0.1)
```

### 1. Check the Wi-Fi status first

Run these on the robot PC before you make the hotspot.

```bash
nmcli radio wifi                  # "enabled" - if not: nmcli radio wifi on
nmcli device status               # lists the Wi-Fi interface name (type "wifi") and what it is connected to
ip -br addr                       # IP address of each interface
```

Note the Wi-Fi interface name (`wlp...` built in, or `wlx...` USB adapter). You need it for `ifname`.

Does it support hotspot (access point) mode?

```bash
nmcli -f WIFI-PROPERTIES device show <interface>      # look for "AP: yes"
sudo apt install iw
iw list | grep -A10 "Supported interface modes"       # must list "AP"
```

Can it be an access point and stay connected to eduroam at the same time?

```bash
iw list | grep -A8 "valid interface combinations"
```

- A line with `#{ managed } <= 1, #{ AP } <= 1` means both at once on the **same** chip.
- If it only shows `#{ AP } <= 1` (no `managed` in the same line), one chip cannot do both.
  Turning the hotspot on drops eduroam on that interface. Use a second Wi-Fi adapter,
  or Ethernet for internet, if you need both.

### 2. Create the hotspot (once)

```bash
nmcli device wifi hotspot ifname <interface> ssid MyHotspot password <long-password>
```

Use a long password. Anyone who joins this network can send `/cmd_vel` to the robot.
This command creates a saved connection named `Hotspot`.

### 3. Start it by itself at boot

By default the hotspot may not start after a reboot. Check, then turn it on:

```bash
nmcli -f connection.autoconnect connection show Hotspot
sudo nmcli connection modify Hotspot connection.autoconnect yes
```

Manual control, if you need it:

```bash
sudo nmcli connection up Hotspot
sudo nmcli connection down Hotspot
```

### 4. Find the robot's hotspot address

```bash
ip -br addr show <interface>      # 10.42.0.x/24 (see the table above)
```

Put that address in the Deck scripts (`ROBOT` in `start_robot.sh` and `save_map.sh`,
`ROBOT_IP` in `start_deck.sh`). It should stay the same between reboots. Use the robot address from the table above.

### 5. On the Steam Deck

Join `MyHotspot` from the Wi-Fi menu. The Deck has no internet while it is on this
network. Switch back to eduroam when you need to update packages or pull the repo.

Test it:

```bash
ping -c 2 10.42.0.87
ssh pion-mm1@10.42.0.87
```

For 70 m outdoors, test the range first. 2.4 GHz reaches farther than 5 GHz:

```bash
sudo nmcli connection modify Hotspot 802-11-wireless.band bg
```

---

## Remote access via OpenVPN

Private lab IPs (e.g. `192.168.50.xxx`) are not reachable from outside the lab.
OpenVPN makes a tunnel so your machine appears to be on the lab network. Only your
**local machine** runs OpenVPN. The robot PC and the big PC do nothing extra.

```
Home / eduroam machine (runs OpenVPN) --> tunnel --> Lab router --> Robot PC, big PC
```

The tunnel works as a bridge: once it is up, you can reach any machine on the lab network,
and a machine on the lab network can reach you through it. That is what the Barrier
section below relies on.

### Ubuntu

```bash
sudo openvpn --config client.ovpn
```

### Windows

1. Install the **OpenVPN GUI** app.
2. Import `client.ovpn` into it.
3. Click **Connect**.

Then SSH works the same on both (Windows Terminal has `ssh` built in):

```bash
ssh erc-i3@192.168.51.151
```

Check the tunnel (Ubuntu):

```bash
ip addr show tun0           # must exist, shows the VPN address
ping -c 2 192.168.50.119    # must reply
```

Jump through a machine that is already reachable (useful on eduroam):

```bash
ssh -J user@10.8.0.6 pion-mm1@<robot-ip>
```

---

## Passwordless SSH with key pairs

Each machine has one key pair:
- **Private key** (`~/.ssh/id_rsa`): stays on your machine, never share it.
- **Public key** (`~/.ssh/id_rsa.pub`): copy it to every machine you want to log in to.

The remote machine keeps your public key in `~/.ssh/authorized_keys`. Your private key
proves who you are, and no password is sent.

```bash
ssh-keygen -t rsa -b 4096              # press Enter through all prompts
ssh-copy-id erc-i3@192.168.51.151      # copy the public key to the remote machine
ssh erc-i3@192.168.51.151              # now logs in without a password
```

SSH works in both directions. Each side needs the other's public key:

```
Laptop  -> Robot PC:  robot PC's authorized_keys has the laptop's public key
Robot PC -> Laptop:   laptop's authorized_keys has the robot PC's public key
```

GitHub works the same way. Paste `id_rsa.pub` into GitHub Settings > SSH Keys, then check:

```bash
ssh -T git@github.com
# Hi <username>! You've successfully authenticated.
```

---

## Copy files between machines

`rsync` over SSH shows progress and can resume.

```bash
# pull from remote to local
rsync -avz --progress dokterkepin@192.168.51.81:~/ws_moveit2/src/ ~/ws_moveit2/src/

# push from local to remote
rsync -avz --progress ~/ws_moveit2/src/ erc-i3@192.168.51.151:~/ws_moveit2/src/
```

---

## Virtual display for headless SSH sessions

RViz2 over SSH on a machine with no monitor (the robot PC) crashes at once:

```
qt.qpa.xcb: could not connect to display
This application failed to start because no Qt platform plugin could be initialized.
```

`$DISPLAY` is empty, so Qt has nowhere to draw. Xvfb makes a fake display in memory.
It only removes the error and shows nothing on a screen.

```bash
sudo apt install xvfb
```

Add to `~/.bashrc` on the robot PC:

```bash
# Virtual monitor: only when no real display is found
if [ -z "$DISPLAY" ] && [ -z "$WAYLAND_DISPLAY" ]; then
    export DISPLAY=:99
    pgrep Xvfb >/dev/null || Xvfb :99 -screen 0 1920x1080x24 &
fi
```

If `QT_QPA_PLATFORM` is `wayland`, Qt tries Wayland and fails under Xvfb. Also add:

```bash
export QT_QPA_PLATFORM=xcb
```

---

## Barrier over OpenVPN + SSH tunnel

Share the laptop's mouse and keyboard with the big PC in the lab, from any network,
using the lab router's OpenVPN.

- **Laptop** (`dokterkepin@dokterkepin`): has the mouse and keyboard, runs the Barrier **server**, connects to the lab VPN.
- **Big PC** (`dokterkepin@erc-rtx5746ti`, LAN address `192.168.50.119`): runs the Barrier **client**.

### How it works

```
laptop (mouse + keyboard)                          big PC (lab LAN, 192.168.50.119)
 +-----------------------+   VPN (tun0)   +--------------------------+
 | Barrier SERVER :24800 | <-- SSH -R --- | 127.0.0.1:24800 (tunnel) | <-- Barrier CLIENT
 +-----------------------+                +--------------------------+
```

- The laptop runs the server, because its mouse and keyboard are the ones shared.
- `ssh -R` makes the big PC open a private port `127.0.0.1:24800`. Anything sent there goes through SSH, across the VPN, to the laptop's server.
- The client connects to `127.0.0.1:24800`. It thinks the server is local.
- The tunnel lives only while that one SSH process is alive. If it dies, the port on the big PC disappears or becomes a dead end (a stale tunnel).

### One-time setup

**Laptop**
1. `sudo apt install barrier`.
2. Open Barrier, choose **Server**. In **Configure Server**, put a second screen named exactly `erc-rtx5746ti` next to the laptop screen.
3. **Barrier > Change Settings**: untick **Enable SSL** (SSH already encrypts it).

**Big PC**
1. Install Barrier and log in with **Ubuntu on Xorg**, not Wayland.
2. Choose **Client**, untick **Auto config**, set **Server IP** to `127.0.0.1` (no port; the port stays `24800` in Change Settings).
3. In Change Settings, untick **Enable SSL** and set **Screen name** to `erc-rtx5746ti`.

### Every time you start

**Step 1. Connect the VPN on the laptop** (any internet works). Check:

```bash
ip addr show tun0
ping -c 2 192.168.50.119
```

**Step 2. Clean up old leftovers.** This fixes most problems.

Laptop:

```bash
pkill -f "ssh .*-R 24800"   # old tunnel
pkill barriers              # old Barrier server
```

Big PC, who holds port 24800:

```bash
sudo ss -ltnp | grep 24800
```

- Nothing printed: the port is free, go on.
- A line with `sshd` and `pid=NNNN`: something holds it. Decide if it is stale (next section).

**Step 3. Start the Barrier server on the laptop.** Open the app, choose Server, click Start.

```bash
ss -ltn | grep 24800        # should show *:24800
```

**Step 4. Open the tunnel from the laptop.** Pick one.

```bash
# window version (keep the window open)
ssh -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -R 24800:localhost:24800 dokterkepin@192.168.50.119

# background version (you can close the terminal)
ssh -fN -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -R 24800:localhost:24800 dokterkepin@192.168.50.119
```

- `ExitOnForwardFailure=yes`: SSH quits with an error if the port is taken, instead of running with no tunnel.
- `ServerAliveInterval=15`: notices a dead connection within about a minute.

**Step 5. Confirm the tunnel on the big PC.**

```bash
sudo ss -ltnp | grep 24800
```

You need `127.0.0.1:24800` with an `sshd` process, and it must be the new one.

**Step 6. Start the client on the big PC.** Server IP `127.0.0.1`, SSL unticked, screen name `erc-rtx5746ti`. Click **Stop**, then **Start**. The log should say `connected to server`.

**Step 7. Use it.** Move the laptop mouse off the screen edge toward the big PC.

### Is the tunnel old (stale) or new?

The listener on the big PC belongs to one `sshd` process, which belongs to one SSH login
from the laptop. If that login is dead on the laptop side, the process and its port can
linger for a while.

1. Get the PID (`sudo` is needed, or the PID column is empty):

   ```bash
   sudo ss -ltnp | grep 24800        # look for users:(("sshd",pid=NNNN,fd=8))
   ```

2. See when it started and compare with when you ran `ssh -R`:

   ```bash
   ps -o pid,lstart,cmd -p NNNN
   ```

   Started at about that time: new. Started earlier (before a VPN restart, or hours ago): old.

### Remove a stale one

First make sure you are not inside that session:

```bash
tty
```

If it prints the same `pts/N` as the stale process, open another terminal first. Then:

```bash
sudo kill NNNN
sudo ss -ltnp | grep 24800     # should print nothing
```
