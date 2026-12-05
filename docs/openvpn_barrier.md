# Barrier over OpenVPN + SSH tunnel (laptop to big PC)

Share the laptop's mouse and keyboard with the big PC in the lab, from any network, using the lab router's OpenVPN.

- **Laptop** (prompt `dokterkepin@dokterkepin`): has the mouse and keyboard, runs the Barrier **server**, connects to the lab VPN.
- **Big PC** (prompt `dokterkepin@erc-rtx5746ti`, LAN address `192.168.50.119`): runs the Barrier **client**.

## How it works

```
laptop (mouse + keyboard)                          big PC (lab LAN, 192.168.50.119)
 +-----------------------+   VPN (tun0)   +--------------------------+
 | Barrier SERVER :24800 | <-- SSH -R --- | 127.0.0.1:24800 (tunnel) | <-- Barrier CLIENT
 +-----------------------+                +--------------------------+
```

- The laptop runs the Barrier server, because its mouse and keyboard are the ones being shared.
- The `ssh -R` command makes the big PC open a private port `127.0.0.1:24800`. Anything sent to that port goes through SSH, across the VPN, to the laptop's Barrier server.
- The big PC's Barrier client connects to `127.0.0.1:24800`. It thinks the server is local, but the traffic travels through the tunnel.
- The tunnel exists only while that one SSH process is alive. If it dies, the port on the big PC either disappears or becomes a dead end (a stale tunnel).

## One-time setup

### Laptop

1. Install Barrier: `sudo apt install barrier`.
2. Open Barrier and choose **Server**. In **Configure Server**, place a second screen named exactly `erc-rtx5746ti` next to the laptop screen.
3. Under **Barrier > Change Settings**, **untick Enable SSL**. The SSH tunnel is already encrypted.

### Big PC

1. Install Barrier and log in with **Ubuntu on Xorg**, not Wayland.
2. Choose **Client**. **Untick Auto config**. Set **Server IP** to `127.0.0.1` (no port). The port is a separate setting in Change Settings and stays at `24800`.
3. In Change Settings, **untick Enable SSL**, and set the **Screen name** to `erc-rtx5746ti`.

## Every time you start (steps 1 to 7)

### Step 1: Connect the VPN on the laptop

Any internet works (eduroam, home, hotspot). Check:

```bash
ip addr show tun0           # must exist, shows the VPN address
ping -c 2 192.168.50.119    # must reply
```

### Step 2: Clean up old leftovers

This step fixes most problems.

On the laptop:

```bash
pkill -f "ssh .*-R 24800"   # stops any old tunnel process
pkill barriers              # stops any old Barrier server
```

On the big PC, check who holds port 24800:

```bash
sudo ss -ltnp | grep 24800
```

- Prints nothing: the port is free. Go to step 3.
- Prints a line with `sshd` and `pid=NNNN`: something holds the port. Find out if it is old or stale using the section "How to tell if a PID is old (stale) or new" below.

### Step 3: Start the Barrier server on the laptop

Open the app, choose Server, click Start. Check:

```bash
ss -ltn | grep 24800        # should show *:24800
```

### Step 4: Open the tunnel

Run this on the laptop. Pick one.

Window version (keep the window open the whole time):

```bash
ssh -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -R 24800:localhost:24800 dokterkepin@192.168.50.119
```

Background version (you can close the terminal afterwards):

```bash
ssh -fN -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -R 24800:localhost:24800 dokterkepin@192.168.50.119
```

The flags matter:

- `ExitOnForwardFailure=yes` makes SSH quit with an error if the port is already taken, instead of silently running without a tunnel.
- `ServerAliveInterval=15` makes it notice a dead connection within about a minute.

### Step 5: Confirm the tunnel on the big PC

```bash
sudo ss -ltnp | grep 24800
```

You need `127.0.0.1:24800` listed with an `sshd` process. Then check it is the new one (see the next section).

### Step 6: Start the Barrier client on the big PC

In the app: Server IP `127.0.0.1`, SSL unticked, screen name `erc-rtx5746ti`. Click **Stop**, then **Start**. The log should say `connected to server`.

### Step 7: Use it

Move the laptop mouse off the screen edge toward the big PC.

## How to tell if a PID is old (stale) or new

The tunnel listener on the big PC is owned by one `sshd` process. That process belongs to one SSH login from the laptop. If the login is dead on the laptop side, the process (and its port) may linger on the big PC for a while. That is a stale tunnel.

1. **Get the PID.** `sudo` is needed, because the process belongs to root:

   ```bash
   sudo ss -ltnp | grep 24800
   ```

   Look for `users:(("sshd",pid=NNNN,fd=8))`. Without `sudo`, the PID column stays empty.

2. **See when that process started:**

   ```bash
   ps -o pid,lstart,cmd -p NNNN
   ```

   Compare `lstart` with the time you ran the `ssh -R` command. If it started at about that time, it is the new tunnel. If it started earlier (before a VPN restart, or hours ago), it is old.


### How to remove a stale one

First check you are not inside that session:

```bash
tty
```

If it prints the same `pts/N` as the stale process, you are inside it, so open another terminal first. Then:

```bash
sudo kill NNNN
sudo ss -ltnp | grep 24800     # should print nothing
```
