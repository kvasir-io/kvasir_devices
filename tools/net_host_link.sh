#!/usr/bin/env bash
# net_host_link.sh: give host_node a place on a real network. The one step of the live checks that needs root.
#
#   net_host_link.sh up nat  <tap> <user> <address/len> <out-interface>
#   net_host_link.sh up lan  <name> <user> <parent-interface>
#   net_host_link.sh up wire <name> <user> <interface> [--cut-connections]
#   net_host_link.sh up avahi <name> <user> <pid> [<interface>]
#   net_host_link.sh up forced <interface> <10|100> <half|full>
#   net_host_link.sh down    <tap or name>
#   net_host_link.sh metrics-flush <address>
#   net_host_link.sh status
#   net_host_link.sh install <user>
#   net_host_link.sh uninstall
#   (any of them with --dry-run first: print what would be done, do nothing)
#
#   nat   A TAP device owned by <user>, <address/len> on this machine's end of it, and one nftables table that
#         masquerades what comes from that subnet out of <out-interface>. The node behind it reaches whatever this
#         machine reaches - the Internet, if it does - and nothing outside reaches the node. Example, with the node
#         at 192.0.2.2 (host_node_static):
#             net_host_link.sh up nat kvnet0 alice 192.0.2.1/24 eth0
#             host_node_static --tap kvnet0 --dns <a resolver> --socks5 1080
#
#   lan   A macvtap interface on <parent-interface>, its character device owned by <user>: the node is a host of
#         its own on that network, with its own hardware address, and takes its address from that network's DHCP
#         server. The network sees a new host; this machine's own interface is left as it is.
#             net_host_link.sh up lan kvmac0 alice eth0
#             host_node --macvtap kvmac0 --socks5 1080
#         (A macvtap in bridge mode cannot talk to its own parent interface: this machine reaches the node through
#         the node's SOCKS front and its log, not by its address.)
#
#   wire  A macvtap interface in passthru mode on <interface>, its character device owned by <user>: every frame
#         of the cable at that interface, both ways, for one process of that user - net_bridge, with a board on
#         the cable (test/net_live/net_ns.py --device macvtap:<name>). While it is up, what the cable's peer sends
#         to this machine arrives there and no longer at this machine's own stack on <interface> - broadcasts and
#         multicasts arrive at both (allmulticast on the macvtap: every group, not only the ones joined there).
#         The interface's addresses are left as they are. A TCP connection this machine
#         holds through <interface> gets no answer any more and ends: with one open the link is refused and the
#         connections are listed (--cut-connections takes it up all the same).
#             net_host_link.sh up wire kvwire0 alice eth1
#             net_ns.py --bridge net_bridge --device macvtap:kvwire0 --address4 <this end>/24 --peer4 <the board> ...
#
#   avahi An avahi-daemon with a D-Bus system bus of its own, in the network namespace of process <pid> (one of
#         <user>'s, never this machine's own namespace), which gets the name <name> (`ip netns attach`): a foreign
#         mDNS responder for a cell of test/net_live/net_ns.py, whose namespace needs no root and has no name. Both
#         daemons see their own /run/dbus and /run/avahi-daemon (bind mounts in a mount namespace of their own;
#         this machine's bus and avahi are not touched); avahi answers as <name> (`_` as `-`), on <interface> only
#         when one is given. Root because avahi-daemon hands its runtime directory to the avahi user, whom a
#         namespace of <user>'s cannot map. Its clients reach it through the socket the command names:
#             net_host_link.sh up avahi kvmdns0 alice 4242 tap0
#             DBUS_SYSTEM_BUS_ADDRESS=unix:path=/run/net_host_link_avahi/kvmdns0/dbus/system_bus_socket \
#                 avahi-resolve -n kvasir.local
#         `down <name>` stops both daemons and removes the name; the namespace lives on while its processes do.
#
#   forced  Autonegotiation off on <interface>, speed and duplex fixed (`ethtool -s`): the peer, a board's PHY
#         still negotiating, sees no negotiation and assumes half duplex (parallel detection) - the duplex
#         mismatch a board has to live with on such a port. `down <interface>` switches
#         autonegotiation back on. Refused on the interface of this machine's default route (it would cut this
#         machine off) and where autonegotiation is off already (nothing to put back).
#             net_host_link.sh up forced eth1 100 full
#
#   metrics-flush  Forget what this machine's TCP cached for <address> (`ip tcp_metrics delete`: RTT, RTTVAR,
#         ssthresh, cwnd, reordering). Linux starts a connection's retransmission timer from a cached RTT; one
#         slow connection to a board makes the first burst of the next run wait seconds for its first repeat. One
#         address, IPv4 or IPv6, no prefix; nothing cached is no error.
#             sudo -n net_host_link metrics-flush 192.0.2.65
#
#   install    Copy this script to /usr/local/sbin/net_host_link (root's, so <user> cannot change what root runs)
#              and let <user> run that copy with sudo, without a password (/etc/sudoers.d/net_host_link): the
#              links come and go with the tests, `sudo -n net_host_link up ...`, nobody types a password. Run it
#              again after this script changed - the copy is what sudo runs. `uninstall` removes both.
#
# Every command that changes something is printed before it runs. `down` undoes exactly what `up` did; what that
# was is kept in /run/net_host_link/<name>. The node itself never needs root: the device is the user's.
set -euo pipefail

STATE=/run/net_host_link
dry=0
if [ "${1:-}" = "--dry-run" ]; then
    dry=1
    shift
fi

say() { printf '%s\n' "$*"; }
die() {
    printf 'net_host_link: %s\n' "$*" >&2
    exit 2
}

# Print a command, then run it (or only print it, with --dry-run).
run() {
    printf '+ %s\n' "$*"
    [ "$dry" = 1 ] || "$@"
}

# Remember a command for `down`, last in first out.
undo_file=
remember() {
    [ "$dry" = 1 ] && return 0
    printf '%s\n' "$*" >>"$undo_file"
}

need_root() {
    [ "$dry" = 1 ] || [ "$(id -u)" = 0 ] || die "this needs root: run it with sudo"
}

# An interface or namespace name: letters, digits, - and _, not first a - (which a command would take for an option).
valid_name() {
    case "$1" in
    '' | -* | *[!A-Za-z0-9_-]*) return 1 ;;
    esac
    [ "${#1}" -le 15 ]
}

usage() {
    sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
    exit 2
}

begin() { # <name>
    valid_name "$1" || die "'$1' is no interface name (letters, digits, - and _, not first a -, at most 15)"
    need_root
    undo_file="$STATE/$1"
    if [ "$dry" = 0 ]; then
        [ ! -e "$undo_file" ] || die "'$1' is up already (net_host_link.sh down $1)"
        mkdir -p "$STATE"
        : >"$undo_file"
    fi
}

up_nat() {
    [ $# = 4 ] || usage
    local tap=$1 user=$2 address=$3 out=$4
    id "$user" >/dev/null 2>&1 || die "no user '$user'"
    [ -e "/sys/class/net/$out" ] || die "no interface '$out'"
    case "$address" in
    */*) ;;
    *) die "'$address' has no prefix length (192.0.2.1/24)" ;;
    esac
    begin "$tap"

    run ip tuntap add dev "$tap" mode tap user "$user"
    remember ip tuntap del dev "$tap" mode tap
    run ip addr add "$address" dev "$tap"
    run ip link set "$tap" up

    # Forwarding, if it is off. What it was is put back by `down`.
    if [ "$(cat /proc/sys/net/ipv4/ip_forward)" != 1 ]; then
        run sysctl -q -w net.ipv4.ip_forward=1
        remember sysctl -q -w net.ipv4.ip_forward=0
    fi

    # One table of its own: masquerade what comes from the TAP out of <out>, and let it be forwarded.
    local table="net_host_link_$tap"
    run nft add table ip "$table"
    remember nft delete table ip "$table"
    run nft add chain ip "$table" postrouting '{ type nat hook postrouting priority srcnat; }'
    run nft add rule ip "$table" postrouting iifname "$tap" oifname "$out" masquerade
    run nft add chain ip "$table" forward '{ type filter hook forward priority filter; }'
    run nft add rule ip "$table" forward iifname "$tap" accept
    run nft add rule ip "$table" forward oifname "$tap" ct state established,related accept

    # A forward chain of another firewall that drops by default (docker's does) drops this traffic too, whatever
    # the table above says: every base chain has to accept. Where iptables has a chain for the user's own rules,
    # or a FORWARD policy of DROP, the two rules go there as well.
    if command -v iptables >/dev/null 2>&1; then
        local chain=
        if iptables -n -L DOCKER-USER >/dev/null 2>&1; then
            chain=DOCKER-USER
        elif iptables -S FORWARD 2>/dev/null | grep -q '^-P FORWARD DROP'; then
            chain=FORWARD
        fi
        if [ -n "$chain" ]; then
            run iptables -I "$chain" 1 -i "$tap" -j ACCEPT
            remember iptables -D "$chain" -i "$tap" -j ACCEPT
            run iptables -I "$chain" 1 -o "$tap" -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
            remember iptables -D "$chain" -o "$tap" -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
        fi
    fi
    say "nat: '$tap' is up for $user, $address here; the node takes another address of that subnet and --tap $tap"
}

# Until udev has handled every event so far - the new interface's among them.
settle() {
    if command -v udevadm >/dev/null 2>&1; then
        udevadm settle --timeout=5 || true
    else
        sleep 1
    fi
}

up_lan() {
    [ $# = 3 ] || usage
    local name=$1 user=$2 parent=$3
    id "$user" >/dev/null 2>&1 || die "no user '$user'"
    [ -e "/sys/class/net/$parent" ] || die "no interface '$parent'"
    begin "$name"

    run ip link add link "$parent" name "$name" type macvtap mode bridge
    remember ip link del "$name"
    run ip link set "$name" up
    if [ "$dry" = 0 ]; then
        local device
        device="/dev/tap$(cat "/sys/class/net/$name/ifindex")"
        # The device node appears a moment after the interface - and udev, where its MACAddressPolicy is
        # `persistent` (systemd's default for virtual devices), replaces the kernel's random hardware address with
        # one of its own a moment later still. A node started before that keeps the first address, receives
        # broadcasts and no unicast at all: wait for udev before saying which address it is.
        settle
        for _ in 1 2 3 4 5 6 7 8 9 10; do
            [ -e "$device" ] && break
            sleep 0.1
        done
        run chown "$user" "$device"
        say "lan: '$name' is up on $parent as $(cat "/sys/class/net/$name/address"); the node takes --macvtap $name"
    else
        say "+ chown $user /dev/tap<index of $name>"
    fi
}

# The TCP connections this machine's own stack holds through an interface - those whose local address is one of the
# interface's -, "<local> -> <peer>" a line.
connections_through() { # <interface>
    local addresses
    addresses=$(ip -o addr show dev "$1" | awk '{ sub(/\/.*/, "", $4); print $4 }')
    [ -n "$addresses" ] || return 0
    ss -Htn state established | awk -v list="$addresses" '
        BEGIN {
            count = split(list, each, "\n")
            for(i = 1; i <= count; ++i) { mine[each[i]] = 1 }
        }
        {
            # 192.0.2.1:40000, [2001:db8::1]:40000, [fe80::1]%eth1:40000
            address = $3
            sub(/:[0-9]+$/, "", address)
            gsub(/[][]/, "", address)
            sub(/%.*/, "", address)
            if(address in mine) { print "    " $3 " -> " $4 }
        }'
}

# The same device as `lan`, in the mode that hands over everything the interface receives.
up_wire() {
    local cut=0
    if [ $# = 4 ] && [ "$4" = --cut-connections ]; then
        cut=1
    elif [ $# != 3 ]; then
        usage
    fi
    local name=$1 user=$2 parent=$3
    id "$user" >/dev/null 2>&1 || die "no user '$user'"
    [ -e "/sys/class/net/$parent" ] || die "no interface '$parent'"
    # What the cable's peer sends to this machine goes to the tap from here on: a connection of this machine's own
    # stack through the interface hears nothing any more and dies of its timeouts - somebody's work, most likely.
    local held
    held=$(connections_through "$parent")
    if [ -n "$held" ]; then
        if [ "$cut" = 0 ]; then
            printf 'net_host_link: this machine holds TCP connections through %s, and they end when what its\n' \
                "$parent" >&2
            printf 'peer sends goes to the tap:\n%s\n' "$held" >&2
            die "end them first, or take the link up all the same: up wire $name $user $parent --cut-connections"
        fi
        say "wire: these TCP connections through $parent end now (--cut-connections):"
        say "$held"
    fi
    begin "$name"

    run ip link add link "$parent" name "$name" type macvtap mode passthru
    remember ip link del "$name"
    # allmulticast: macvlan hands a multicast frame to a macvtap only if the group is in that device's own filter
    # (macvlan_handle_frame, mc_filter; in passthru mode too), and nothing joins a group on the wire: a board's
    # mDNS questions to 224.0.0.251 never reached net_bridge while its unicast did.
    run ip link set "$name" up allmulticast on
    if [ "$dry" = 0 ]; then
        local device
        device="/dev/tap$(cat "/sys/class/net/$name/ifindex")"
        # The device node appears a moment after the interface (and udev's work on it with it: see up_lan).
        settle
        for _ in 1 2 3 4 5 6 7 8 9 10; do
            [ -e "$device" ] && break
            sleep 0.1
        done
        run chown "$user" "$device"
        say "wire: '$name' is up on $parent; net_ns.py takes --device macvtap:$name"
    else
        say "+ chown $user /dev/tap<index of $name>"
    fi
}

# avahi-daemon and its own system bus, in the network namespace of a process of <user>'s, named <name>.
AVAHI_STATE=/run/net_host_link_avahi
# Run by `ip netns exec`, in a mount namespace of its own (a slave of this machine's: nothing here goes back): the two
# runtime directories become the cell's, then the bus starts, then avahi on it. A fixed text; the directory comes as
# $1, never spliced in.
AVAHI_START='mount --bind "$1/dbus" /run/dbus && mount --bind "$1/avahi-daemon" /run/avahi-daemon && '
AVAHI_START+='dbus-daemon --system --fork && avahi-daemon --daemonize --file="$1/avahi-daemon.conf"'

up_avahi() {
    [ $# = 3 ] || [ $# = 4 ] || usage
    local name=$1 user=$2 pid=$3 interface=${4:-}
    id "$user" >/dev/null 2>&1 || die "no user '$user'"
    case "$pid" in
    '' | *[!0-9]*) die "'$pid' is no process id" ;;
    esac
    [ -d "/proc/$pid" ] || die "no process $pid"
    [ "$(stat -c %u "/proc/$pid")" = "$(id -u "$user")" ] || die "process $pid is not $user's"
    # avahi in this machine's own namespace would answer for it on every network it is on.
    local theirs ours
    theirs=$(readlink "/proc/$pid/ns/net") || die "no namespace of process $pid"
    ours=$(readlink "/proc/$$/ns/net") || die "no namespace of this shell"
    [ "$theirs" != "$ours" ] ||
        die "process $pid is in this machine's own network namespace: give one of a cell (net_ns.py)"
    if [ -n "$interface" ]; then
        valid_name "$interface" || die "'$interface' is no interface name"
    fi
    command -v dbus-daemon >/dev/null 2>&1 || die "no dbus-daemon: install dbus"
    command -v avahi-daemon >/dev/null 2>&1 || die "no avahi-daemon: install avahi"
    begin "$name"
    local dir="$AVAHI_STATE/$name"
    [ "$dry" = 1 ] || [ ! -e "$dir" ] || die "$dir is left from before: remove it"

    run ip netns attach "$name" "$pid"
    remember ip netns delete "$name"
    # The process may have ended since the checks above and its number gone to one of this machine's own: what the
    # name holds now is checked again.
    if [ "$dry" = 0 ]; then
        local named own
        named=$(stat -L -c %d:%i "/run/netns/$name") || die "no namespace named $name: run net_host_link.sh down $name"
        own=$(stat -L -c %d:%i "/proc/$$/ns/net") || die "no namespace of this shell"
        [ "$named" != "$own" ] ||
            die "process $pid ended before its namespace got the name: run net_host_link.sh down $name"
    fi
    run mkdir -p -m 0755 "$AVAHI_STATE" "$dir" "$dir/dbus" "$dir/avahi-daemon"
    remember rm -rf -- "$dir"
    local config="[server]
host-name=${name//_/-}
use-ipv4=yes
use-ipv6=yes
${interface:+allow-interfaces=$interface}
[wide-area]
enable-wide-area=no
[publish]
publish-workstation=no
publish-hinfo=no"
    say "+ write $dir/avahi-daemon.conf: $(printf '%s' "$config" | tr '\n' ' ')"
    [ "$dry" = 1 ] || printf '%s\n' "$config" >"$dir/avahi-daemon.conf"
    # The mount point (avahi's own package makes it at boot where avahi runs; here it may not).
    run mkdir -p /run/avahi-daemon
    # Stopped by the pid files the daemons write into the cell's directories, and only while that pid is still
    # the daemon's (-x).
    remember pkill -F "$dir/dbus/pid" -x dbus-daemon
    remember pkill -F "$dir/avahi-daemon/pid" -x avahi-daemon
    run ip netns exec "$name" sh -c "$AVAHI_START" net_host_link "$dir"
    say "avahi: up as ${name//_/-}.local in the network namespace '$name' (process $pid);" \
        "its bus: DBUS_SYSTEM_BUS_ADDRESS=unix:path=$dir/dbus/system_bus_socket"
}

# One address, IPv4 or IPv6, without a prefix length - checked here, so that nothing but an address reaches `ip`.
valid_address() {
    local part
    # No leading zero: `ip` reads 010 as octal, another address than the one printed.
    local d='(0|[1-9][0-9]{0,2})'
    if [[ $1 =~ ^$d\.$d\.$d\.$d$ ]]; then
        for part in "${BASH_REMATCH[@]:1}"; do
            [ $((10#$part)) -le 255 ] || return 1
        done
        return 0
    fi
    # An IPv6 address in text: hex digits, colons and at most an IPv4 tail; `ip` refuses what is still no address.
    [[ $1 =~ ^[0-9A-Fa-f:.]{2,45}$ && $1 == *:* ]]
}

up_forced() {
    [ $# = 3 ] || usage
    local interface=$1 speed=$2 duplex=$3
    case "$speed" in 10 | 100) ;; *) die "'$speed' is no speed this sets (10 or 100)" ;; esac
    case "$duplex" in half | full) ;; *) die "'$duplex' is no duplex (half or full)" ;; esac
    valid_name "$interface" || die "'$interface' is no interface name"
    [ -e "/sys/class/net/$interface" ] || die "no interface '$interface'"
    # The interface of a default route carries this machine's own traffic: a forced link there may cut it off.
    if ip -o route show default | grep -qw -- "dev $interface"; then
        die "'$interface' carries this machine's default route: not forced"
    fi
    command -v ethtool >/dev/null 2>&1 || die "no ethtool"
    # C: the answer is matched by its English text. No `--`: ethtool refuses it; valid_name keeps a leading - out.
    LC_ALL=C ethtool "$interface" 2>/dev/null | grep -q '^[[:space:]]*Auto-negotiation: on' ||
        die "'$interface' does not negotiate now: nothing to put back, not forced"
    begin "$interface"
    run ethtool -s "$interface" autoneg off speed "$speed" duplex "$duplex"
    remember ethtool -s "$interface" autoneg on
    say "forced: '$interface' at $speed Mbit/s $duplex duplex; down $interface negotiates again"
}

metrics_flush() {
    [ $# = 1 ] || usage
    valid_address "$1" || die "'$1' is no IPv4 or IPv6 address (one address, no prefix length)"
    need_root
    printf '+ ip tcp_metrics delete address %s\n' "$1"
    [ "$dry" = 0 ] || return 0
    local said
    # C: the kernel's answer is matched by its English text below.
    if said=$(LC_ALL=C ip tcp_metrics delete address "$1" 2>&1); then
        say "metrics-flush: $1 forgotten"
    # ESRCH: the kernel had no entry for the address (net/ipv4/tcp_metrics.c, tcp_metrics_nl_cmd_del).
    elif [[ $said == *"No such process"* ]]; then
        say "metrics-flush: nothing cached for $1"
    else
        die "ip tcp_metrics delete address $1: $said"
    fi
}

down() {
    [ $# = 1 ] || usage
    valid_name "$1" || die "'$1' is no interface name"
    need_root
    undo_file="$STATE/$1"
    [ "$dry" = 1 ] || [ -e "$undo_file" ] || die "'$1' is not up (nothing recorded in $undo_file)"
    if [ "$dry" = 1 ]; then
        say "+ (the commands recorded in $undo_file, last first)"
        return 0
    fi
    # Last in, first out; a step that fails (the device is gone already) does not stop the rest.
    tac "$undo_file" | while IFS= read -r command; do
        printf '+ %s\n' "$command"
        # The lines are this script's own, written by `remember` above, into a directory only root writes.
        bash -c "$command" || printf 'net_host_link: that failed; going on\n' >&2
    done
    rm -f "$undo_file"
    say "'$1' is down"
}

status() {
    if [ -d "$STATE" ] && [ -n "$(ls -A "$STATE" 2>/dev/null)" ]; then
        for file in "$STATE"/*; do
            say "$(basename "$file"): up; down will run"
            tac "$file" | sed 's/^/    /'
        done
    else
        say "nothing is up"
    fi
}

INSTALLED=/usr/local/sbin/net_host_link
SUDOERS=/etc/sudoers.d/net_host_link

install_copy() {
    [ $# = 1 ] || usage
    local user=$1
    id "$user" >/dev/null 2>&1 || die "no user '$user'"
    need_root
    command -v visudo >/dev/null 2>&1 || die "no visudo: sudo is not installed"
    run install -o root -g root -m 0755 "$0" "$INSTALLED"
    local rule="$user ALL=(root) NOPASSWD: $INSTALLED"
    say "+ write $SUDOERS: $rule"
    if [ "$dry" = 0 ]; then
        local temp
        temp=$(mktemp)
        printf '%s\n' "$rule" >"$temp"
        # A broken sudoers file locks everyone out of sudo: checked before it is put in place.
        visudo -c -q -f "$temp" || {
            rm -f "$temp"
            die "visudo refuses the rule; nothing installed in $SUDOERS"
        }
        install -o root -g root -m 0440 "$temp" "$SUDOERS"
        rm -f "$temp"
    fi
    say "installed: $user runs 'sudo -n $(basename "$INSTALLED") up|down|metrics-flush|status ...' without a password"
}

uninstall_copy() {
    [ $# = 0 ] || usage
    need_root
    run rm -f "$SUDOERS" "$INSTALLED"
    say "uninstalled"
}

case "${1:-}" in
install)
    shift
    install_copy "$@"
    ;;
uninstall)
    shift
    uninstall_copy "$@"
    ;;
up)
    shift
    case "${1:-}" in
    nat)
        shift
        up_nat "$@"
        ;;
    lan)
        shift
        up_lan "$@"
        ;;
    wire)
        shift
        up_wire "$@"
        ;;
    avahi)
        shift
        up_avahi "$@"
        ;;
    forced)
        shift
        up_forced "$@"
        ;;
    *) usage ;;
    esac
    ;;
down)
    shift
    down "$@"
    ;;
metrics-flush)
    shift
    metrics_flush "$@"
    ;;
status) status ;;
*) usage ;;
esac
