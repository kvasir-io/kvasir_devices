"""Mutants test/net_live/net_host_link_test.py has to notice (tools/net_mutate.py): what `metrics-flush`, `up avahi`
and `up forced` check before root runs anything. The test needs no build; the target is only what net_mutate builds
before a run."""

_FILE = 'tools/net_host_link.sh'
_COMMAND = ['python3', '-B', '{repo}/test/net_live/net_host_link_test.py']


def _mutant(name, old, new):
    return {'name': name, 'file': _FILE, 'old': old, 'new': new, 'target': 'host_node_static_small',
            'command': _COMMAND}


MUTANTS = [
    _mutant('an IPv4 part over 255 is taken', '            [ $((10#$part)) -le 255 ] || return 1',
            '            [ $((10#$part)) -le 999 ] || return 1'),
    _mutant('an IPv6 address may hold any character', "    [[ $1 =~ ^[0-9A-Fa-f:.]{2,45}$ && $1 == *:* ]]",
            "    [[ $1 =~ ^.{2,45}$ && $1 == *:* ]]"),
    _mutant('an IPv6 address needs no colon', "    [[ $1 =~ ^[0-9A-Fa-f:.]{2,45}$ && $1 == *:* ]]",
            "    [[ $1 =~ ^[0-9A-Fa-f:.]{2,45}$ ]]"),
    _mutant('metrics-flush without root', "    need_root\n    printf '+ ip tcp_metrics delete address",
            "    printf '+ ip tcp_metrics delete address"),
    _mutant('a dry run deletes',
            '    [ "$dry" = 0 ] || return 0\n    local said', '    local said'),
    _mutant('nothing cached is an error', '    elif [[ $said == *"No such process"* ]]; then',
            '    elif false; then'),
    _mutant('every failure reads as nothing cached', '    elif [[ $said == *"No such process"* ]]; then',
            '    elif true; then'),
    _mutant("avahi in this machine's own namespace",
            '    [ "$theirs" != "$ours" ] ||', '    true ||'),
    _mutant("avahi in another user's process", '    [ "$(stat -c %u "/proc/$pid")" = "$(id -u "$user")" ] ||'
            ' die "process $pid is not $user\'s"', '    true'),
    _mutant('a process id may be a path', "    '' | *[!0-9]*) die \"'$pid' is no process id\" ;;",
            "    '') die \"'$pid' is no process id\" ;;"),
    _mutant("avahi's interface unchecked",
            '        valid_name "$interface" || die "\'$interface\' is no interface name"', '        true'),
    _mutant('the directory spliced into the start text', '    run ip netns exec "$name" sh -c "$AVAHI_START"'
            ' net_host_link "$dir"', '    run ip netns exec "$name" sh -c "${AVAHI_START//\\$1/$dir}"'),
    _mutant('an IPv4 part may have a leading zero (ip reads it as octal)', "    local d='(0|[1-9][0-9]{0,2})'",
            "    local d='([0-9]{1,3})'"),
    _mutant("the kernel's answer read in the caller's language",
            '    if said=$(LC_ALL=C ip tcp_metrics delete', '    if said=$(ip tcp_metrics delete'),
    _mutant('a name that holds this machine\'s namespace is kept', '        [ "$named" != "$own" ] ||',
            '        true ||'),
    _mutant('down leaves avahi running',
            '    remember pkill -F "$dir/avahi-daemon/pid" -x avahi-daemon\n', ''),
    _mutant('down stops whatever process the pid file names', '"$dir/avahi-daemon/pid" -x avahi-daemon',
            '"$dir/avahi-daemon/pid" avahi'),
    _mutant('down stops the bus before avahi',
            '    remember pkill -F "$dir/dbus/pid" -x dbus-daemon\n    remember pkill -F "$dir/avahi-daemon/pid" -x'
            ' avahi-daemon\n', '    remember pkill -F "$dir/avahi-daemon/pid" -x avahi-daemon\n    remember pkill -F'
            ' "$dir/dbus/pid" -x dbus-daemon\n'),
    _mutant("down leaves the cell's directory",
            '    remember rm -rf -- "$dir"\n', ''),
    _mutant('down leaves the name',
            '    remember ip netns delete "$name"\n', ''),
    _mutant('a name may begin with a dash', "    '' | -* | *[!A-Za-z0-9_-]*) return 1 ;;",
            "    '' | *[!A-Za-z0-9_-]*) return 1 ;;"),
    _mutant('forced on the default route interface',
            '    if ip -o route show default | grep -qw -- "dev $interface"; then', '    if false; then'),
    _mutant('forced where autonegotiation is off already',
            "    LC_ALL=C ethtool \"$interface\" 2>/dev/null | grep -q '^[[:space:]]*Auto-negotiation: on' ||",
            '    true ||'),
    _mutant('forced at any speed', '    case "$speed" in 10 | 100) ;;',
            '    case "$speed" in *) ;;'),
    _mutant('forced without root',
            '    begin "$interface"\n    run ethtool', '    run ethtool'),
    _mutant('the wire passes only joined multicast groups', '    run ip link set "$name" up allmulticast on',
            '    run ip link set "$name" up'),
]
