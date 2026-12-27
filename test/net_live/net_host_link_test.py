#!/usr/bin/env python3
"""tools/net_host_link.sh, as far as it goes without root: `--dry-run up
wire`, which looks at this machine's TCP connections before it takes an
interface's traffic away from this machine's own stack; `metrics-flush`, which
lets nothing but one address reach `ip tcp_metrics delete` and reads the
kernel's "nothing cached" as no error; `--dry-run up avahi`, which puts
avahi-daemon only into the network namespace of a process of the user's that is
not this machine's own.

`ip`, `ss` and `id` are made-up programs in front of the real ones (PATH):
the test reads no interface, no socket table and no user list of the machine
it runs on. The interface is `lo` - the one the script finds on every machine.
The avahi cases make a network namespace of their own (`unshare -rn`, no
privilege) for a process to name; where that is not allowed they are skipped.

    python3 -B net_host_link_test.py
"""
import os
import pathlib
import pwd
import shutil
import stat
import subprocess
import tempfile
import unittest

HERE = pathlib.Path(__file__).resolve()
SCRIPT = HERE.parents[2] / "tools" / "net_host_link.sh"

ADDRESSES = """\
1: lo    inet 192.0.2.1/24 brd 192.0.2.255 scope global lo\\       valid_lft
1: lo    inet6 fe80::1/64 scope link \\       valid_lft forever
"""
ADDED = "+ ip link add link lo name kvwire0 type macvtap mode passthru"
WIRE = ("up", "wire", "kvwire0", "someone", "lo")
ELSEWHERE = "0      0      198.51.100.7:40000 203.0.113.9:443\n"
THROUGH_IT = "0      12     192.0.2.1:46154 192.0.2.15:15374\n"


# Logs its arguments, and whether the directory of the pid file it is given
# (-F) is still there.
PKILL = ('f=; prev=; for a in "$@"; do [ "$prev" = -F ] && f=$a; prev=$a; done\n'
         'there=; [ -n "$f" ] && [ -d "${{f%/*}}" ] && there=" (there)"\n'
         'echo "pkill $*$there" >>"{calls}"\n')

# Somebody without root. Not this process's uid: a CI container runs the
# tests as root.
NOBODY = 65534

# `id -u`: who runs it; `id -u USER`: that user's uid; `id USER`: known.
ID = ('if [ "$*" = -u ]; then echo {root}; '
      'elif [ "$1" = -u ]; then echo {me}; fi\n')


def script(*arguments: str, ip: str, uid: int | None = None,
           sockets: str = "", me: int | None = None,
           around: tuple[str, ...] = (),
           ethtool: str = "exit 0\n"
           ) -> tuple[subprocess.CompletedProcess, str]:
    """net_host_link.sh ARGUMENTS with the made-up programs: `ip` runs the
    shell text `ip` (after writing its arguments, one call a line, to a log),
    `pkill` only writes its arguments to the same log, `ss` prints `sockets`,
    `id -u` prints `uid` (NOBODY's when None, so `need_root` refuses),
    `id -u USER` `me` (this process's uid when None) and `id USER` succeeds;
    `ethtool` logs like `ip` and runs the shell text `ethtool`; dbus-daemon
    and avahi-daemon are there (they never run). With `around`, a shell text
    run instead of the script, with the script's path as $0 and the ARGUMENTS
    after it. Returns the run and the log."""
    with tempfile.TemporaryDirectory(prefix="net_host_link_test_") as made:
        fakes = pathlib.Path(made)
        calls = fakes / "ip_calls"
        root = NOBODY if uid is None else uid
        user_id = os.getuid() if me is None else me
        for name, body in (
                ("ip", f'echo "ip $*" >>"{calls}"\n{ip}'),
                ("pkill", PKILL.format(calls=calls)),
                ("ss", f"cat <<'END'\n{sockets}END\n"),
                ("id", ID.format(root=root, me=user_id)),
                ("ethtool", f'echo "ethtool $*" >>"{calls}"\n{ethtool}'),
                ("dbus-daemon", "exit 1\n"),
                ("avahi-daemon", "exit 1\n")):
            program = fakes / name
            program.write_text("#!/bin/sh\n" + body)
            program.chmod(program.stat().st_mode | stat.S_IXUSR)
        path = f"{fakes}{os.pathsep}{os.environ.get('PATH', os.defpath)}"
        command = ["bash", str(SCRIPT), *arguments]
        if around:
            command = [*around, str(SCRIPT), *arguments]
        done = subprocess.run(command, capture_output=True, text=True,
                              timeout=60, check=False, env={"PATH": path})
        return done, calls.read_text() if calls.exists() else ""


def link(sockets: str, *arguments: str) -> subprocess.CompletedProcess:
    """`net_host_link.sh --dry-run ARGUMENTS` on a machine whose `lo` has
    ADDRESSES and whose established TCP connections are `sockets` (lines as
    `ss -Htn state established` prints them)."""
    return script("--dry-run", *arguments, sockets=sockets,
                  ip=f"cat <<'END'\n{ADDRESSES}END\n")[0]


class Wire(unittest.TestCase):
    def test_no_connection_through_the_interface(self):
        done = link(ELSEWHERE, *WIRE)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn(ADDED, done.stdout)
        # Every multicast group reaches the macvtap, not only the ones joined on it (a board's mDNS questions).
        self.assertIn("+ ip link set kvwire0 up allmulticast on", done.stdout)
        self.assertEqual(done.stderr, "")

    def test_a_connection_through_the_interface_refuses_the_link(self):
        done = link(ELSEWHERE + THROUGH_IT, *WIRE)
        self.assertEqual(done.returncode, 2)
        self.assertNotIn("ip link add", done.stdout)
        self.assertIn("192.0.2.1:46154 -> 192.0.2.15:15374", done.stderr)
        self.assertNotIn("198.51.100.7", done.stderr)
        self.assertIn("up wire kvwire0 someone lo --cut-connections",
                      done.stderr)

    def test_a_link_local_connection_counts(self):
        done = link("0      0      [fe80::1]%lo:40000 [fe80::2]%lo:15373\n",
                    *WIRE)
        self.assertEqual(done.returncode, 2)
        self.assertIn("[fe80::1]%lo:40000 -> [fe80::2]%lo:15373", done.stderr)

    def test_an_address_that_only_begins_alike_does_not(self):
        done = link("0      0      192.0.2.10:40000 192.0.2.15:15373\n",
                    *WIRE)
        self.assertEqual(done.returncode, 0, done.stderr)

    def test_cut_connections_takes_it_up_and_says_which(self):
        done = link(THROUGH_IT, *WIRE, "--cut-connections")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("192.0.2.1:46154 -> 192.0.2.15:15374", done.stdout)
        self.assertIn(ADDED, done.stdout)

    def test_a_name_that_reads_as_an_option_is_refused(self):
        done = link("", "up", "wire", "-kvwire0", "someone", "lo")
        self.assertEqual(done.returncode, 2)
        self.assertNotIn("ip link add", done.stdout)
        self.assertIn("is no interface name", done.stderr)

    def test_another_fourth_argument_is_a_usage_error(self):
        done = link("", *WIRE, "--cut")
        self.assertEqual(done.returncode, 2)
        self.assertNotIn("ip link add", done.stdout)
        self.assertIn("up wire <name> <user> <interface> [--cut-connections]",
                      done.stdout)


NEGOTIATES = "cat <<'END'\n\tSpeed: 100Mb/s\n\tAuto-negotiation: on\nEND\n"
FORCED_OFF = "cat <<'END'\n\tSpeed: 100Mb/s\n\tAuto-negotiation: off\nEND\n"
ROUTE_ELSEWHERE = "echo 'default via 198.51.100.1 dev eth9 proto dhcp'\n"
ROUTE_HERE = "echo 'default via 192.0.2.254 dev lo proto dhcp'\n"


class Forced(unittest.TestCase):
    """`up forced`: autonegotiation off on one interface, never the one of the
    default route, never where there is nothing to put back; `down` puts
    autonegotiation back."""

    def forced(self, *arguments, ip=ROUTE_ELSEWHERE, ethtool=NEGOTIATES,
               uid=None):
        return script("up", "forced", *arguments, ip=ip, ethtool=ethtool,
                      uid=uid)

    def test_dry_run_says_what_it_would_set_and_sets_nothing(self):
        done, calls = script("--dry-run", "up", "forced", "lo", "100", "full",
                             ip=ROUTE_ELSEWHERE, ethtool=NEGOTIATES)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("+ ethtool -s lo autoneg off speed 100 duplex full",
                      done.stdout)
        self.assertNotIn("ethtool -s", calls)

    def test_the_default_route_interface_is_refused(self):
        done, calls = self.forced("lo", "100", "full", ip=ROUTE_HERE, uid=0)
        self.assertEqual(done.returncode, 2)
        self.assertIn("default route", done.stderr)
        self.assertNotIn("ethtool -s", calls)

    def test_a_link_already_forced_is_refused(self):
        done, calls = self.forced("lo", "100", "full", ethtool=FORCED_OFF,
                                  uid=0)
        self.assertEqual(done.returncode, 2)
        self.assertIn("does not negotiate now", done.stderr)
        self.assertNotIn("ethtool -s", calls)

    def test_speed_duplex_and_name_are_checked(self):
        for arguments in (("lo", "1000", "full"), ("lo", "100", "both"),
                          ("-lo", "100", "full"), ("lo", "100"),
                          ("nosuch0", "100", "full")):
            with self.subTest(arguments=arguments):
                done, calls = self.forced(*arguments, uid=0)
                self.assertEqual(done.returncode, 2)
                self.assertNotIn("ethtool -s", calls)

    def test_without_root_it_refuses(self):
        done, calls = self.forced("lo", "100", "full")
        self.assertEqual(done.returncode, 2)
        self.assertIn("needs root", done.stderr)
        self.assertNotIn("ethtool -s", calls)


FLUSH = "+ ip tcp_metrics delete address "
NO_ENTRY = 'echo "RTNETLINK answers: No such process" >&2; exit 2\n'


class MetricsFlush(unittest.TestCase):
    def test_dry_run_says_what_it_would_delete_and_deletes_nothing(self):
        for address in ("192.0.2.65", "2001:db8::41", "fe80::2",
                        "::ffff:192.0.2.65", "0.0.0.0", "255.255.255.255"):
            with self.subTest(address=address):
                done, calls = script("--dry-run", "metrics-flush", address,
                                     ip="exit 0\n")
                self.assertEqual(done.returncode, 0, done.stderr)
                self.assertIn(FLUSH + address, done.stdout)
                self.assertEqual(calls, "")

    def test_nothing_but_one_address_gets_through(self):
        for refused in ("192.0.2.256", "192.0.2.0/24", "192.0.2", "1.2.3.4.5",
                        "192.0.2.65 ", "-a", "all", "2001:db8::/32",
                        "fe80::1%lo", "192.0.2.1;reboot", "$(reboot)", "::1 x",
                        "010.0.0.1", "192.0.2.065", "0x0a.0.0.1",
                        "a" * 46 + ":", ":"):
            for dry in (["--dry-run"], []):
                with self.subTest(address=refused, dry=dry):
                    done, calls = script(*dry, "metrics-flush", refused,
                                         ip="exit 0\n", uid=0)
                    self.assertEqual(done.returncode, 2)
                    self.assertIn("is no IPv4 or IPv6 address", done.stderr)
                    self.assertNotIn(FLUSH, done.stdout)
                    self.assertEqual(calls, "")

    def test_one_address_and_nothing_else(self):
        for arguments in ([], ["192.0.2.65", "192.0.2.66"]):
            with self.subTest(arguments=arguments):
                done, calls = script("metrics-flush", *arguments,
                                     ip="exit 0\n", uid=0)
                self.assertEqual(done.returncode, 2)
                self.assertIn("metrics-flush <address>", done.stdout)
                self.assertEqual(calls, "")

    def test_without_root_it_refuses(self):
        done, calls = script("metrics-flush", "192.0.2.65", ip="exit 0\n")
        self.assertEqual(done.returncode, 2)
        self.assertIn("this needs root", done.stderr)
        self.assertEqual(calls, "")

    def test_a_cached_entry_is_deleted(self):
        done, calls = script("metrics-flush", "192.0.2.65", ip="exit 0\n",
                             uid=0)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(calls, "ip tcp_metrics delete address 192.0.2.65\n")
        self.assertIn("192.0.2.65 forgotten", done.stdout)

    def test_nothing_cached_is_no_error(self):
        # The kernel's -ESRCH for an address it holds nothing for.
        done, calls = script("metrics-flush", "2001:db8::41", ip=NO_ENTRY,
                             uid=0)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(calls, "ip tcp_metrics delete address 2001:db8::41\n")
        self.assertIn("nothing cached for 2001:db8::41", done.stdout)

    def test_nothing_cached_is_read_in_any_language(self):
        # The kernel's answer is strerror's text, in the caller's language.
        done, _ = script(
            "metrics-flush", "192.0.2.65", uid=0,
            ip='if [ "$LC_ALL" = C ]; then echo "RTNETLINK answers: No such '
               'process"; else echo "RTNETLINK answers: Kein passender '
               'Prozess gefunden"; fi >&2; exit 2\n')
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("nothing cached for 192.0.2.65", done.stdout)

    def test_another_failure_is_one(self):
        done, _ = script(
            "metrics-flush", "192.0.2.65", uid=0,
            ip='echo "RTNETLINK answers: Operation not permitted" >&2; '
               'exit 2\n')
        self.assertEqual(done.returncode, 2)
        self.assertIn("Operation not permitted", done.stderr)
        self.assertNotIn("forgotten", done.stdout)
        self.assertNotIn("nothing cached", done.stdout)


ATTACH = "+ ip netns attach "
ME = str(os.getuid())


def user() -> str:
    """This process's user, by name (`id USER` is made up; `stat` is not)."""
    return pwd.getpwuid(os.getuid()).pw_name


class Avahi(unittest.TestCase):
    """`--dry-run up avahi`: what it checks before it names a namespace."""

    def setUp(self):
        unshare = shutil.which("unshare")
        if unshare is None or not pathlib.Path("/proc/self/ns/net").exists():
            self.skipTest("no unshare or no /proc/*/ns: not Linux")
        # A process in a network namespace of its own, as net_ns.py makes one.
        self.cell = subprocess.Popen(
            [unshare, "--user", "--map-root-user", "--net", "sleep", "60"],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        for _ in range(100):
            if self.cell.poll() is not None:
                break
            ours = os.readlink("/proc/self/ns/net")
            try:
                if os.readlink(f"/proc/{self.cell.pid}/ns/net") != ours:
                    return
            except OSError:
                pass
            subprocess.run(["sleep", "0.05"], check=False)
        self.cell.kill()
        self.cell.wait()
        self.skipTest("unprivileged network namespaces are not allowed here")

    def tearDown(self):
        self.cell.kill()
        self.cell.wait()
        self.cell.stderr.close()

    def up(self, *arguments: str) -> subprocess.CompletedProcess:
        done, calls = script("--dry-run", "up", "avahi", *arguments,
                             ip="exit 0\n")
        self.assertEqual(calls, "")
        return done

    def test_a_cells_namespace_gets_the_name_and_avahi(self):
        done = self.up("kvmdns0", user(), str(self.cell.pid), "tap0")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn(f"{ATTACH}kvmdns0 {self.cell.pid}", done.stdout)
        self.assertIn("host-name=kvmdns0", done.stdout)
        self.assertIn("allow-interfaces=tap0", done.stdout)
        # The directory goes to the fixed start text as an argument of its own.
        self.assertRegex(done.stdout,
                         r"\+ ip netns exec kvmdns0 sh -c .*\$1/dbus.*"
                         r" net_host_link /run/net_host_link_avahi/kvmdns0\n")
        self.assertIn("unix:path=/run/net_host_link_avahi/kvmdns0/dbus/"
                      "system_bus_socket", done.stdout)

    def test_without_an_interface_it_answers_on_every_one(self):
        done = self.up("kv_mdns", user(), str(self.cell.pid))
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("host-name=kv-mdns", done.stdout)
        self.assertNotIn("allow-interfaces", done.stdout)

    def test_never_this_machines_own_namespace(self):
        done = self.up("kvmdns0", user(), str(os.getpid()))
        self.assertEqual(done.returncode, 2)
        self.assertIn("this machine's own network namespace", done.stderr)
        self.assertNotIn(ATTACH, done.stdout)

    def test_never_another_users_process(self):
        if ME == "0":
            self.skipTest("run as root: every process is this user's")
        done = self.up("kvmdns0", user(), "1")
        self.assertEqual(done.returncode, 2)
        self.assertIn("process 1 is not", done.stderr)
        self.assertNotIn(ATTACH, done.stdout)

    def test_names_and_numbers_are_checked(self):
        pid = str(self.cell.pid)
        for arguments in (("kv;reboot", user(), pid),
                          ("-kvmdns0", user(), pid),
                          ("kvmdns0_too_long", user(), pid),
                          ("", user(), pid),
                          ("kvmdns0", user(), f"{pid};reboot"),
                          ("kvmdns0", user(), f"$({pid})"),
                          ("kvmdns0", user(), f"../proc/{pid}"),
                          ("kvmdns0", user(), "self"),
                          ("kvmdns0", user(), ""),
                          ("kvmdns0", user(), "999999999"),
                          ("kvmdns0", user(), pid, "tap0;reboot"),
                          ("kvmdns0", user(), pid, "-x"),
                          ("kvmdns0", user()),
                          ("kvmdns0", user(), pid, "tap0", "tap1")):
            with self.subTest(arguments=arguments):
                done = self.up(*arguments)
                self.assertEqual(done.returncode, 2)
                self.assertNotIn(ATTACH, done.stdout)

    def up_and_down(self, ip: str) -> tuple[subprocess.CompletedProcess, str]:
        """`up avahi` and `down` run for real (not --dry-run) as root of a
        user and mount namespace of their own, with a tmpfs over /run, for a
        cell started in there: what they write and remove is seen, `ip` and
        `pkill` are made up."""
        if tempfile.gettempdir().startswith("/run"):
            self.skipTest("the temporary directory is under /run")
        namespace = (shutil.which("unshare"), "--user", "--map-root-user",
                     "--mount", "sh", "-c")
        # A container may allow the namespaces and still refuse every mount
        # (Docker's AppArmor profile): asked alone, so that a failure of the
        # script itself is never taken for it.
        mounts = subprocess.run([*namespace, "mount -t tmpfs tmpfs /run"],
                                capture_output=True, text=True, check=False)
        if mounts.returncode != 0:
            self.skipTest("no mount in a user namespace here: "
                          + mounts.stderr.strip())
        done, calls = script(
            "kvmdns0", user(), "tap0", ip=ip, uid=0, me=0,
            around=(*namespace, UP_DOWN))
        if done.returncode in (98, 99):
            self.skipTest("no tmpfs or no network namespace in a user "
                          "namespace here")
        self.assertIn("== cell ", done.stdout, done.stderr)
        cell = done.stdout.split("== cell ")[1].split("\n")[0]
        return done, calls.replace(f" {cell}\n", " CELL\n")

    def test_down_stops_both_daemons_then_removes_what_up_made(self):
        done, calls = self.up_and_down(NETNS)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("== up rc 0", done.stdout)
        config = done.stdout.split("== config\n")[1].split("==")[0]
        self.assertIn("host-name=kvmdns0\n", config)
        self.assertIn("allow-interfaces=tap0\n", config)
        self.assertIn("enable-wide-area=no\n", config)
        state = "/run/net_host_link_avahi/kvmdns0"
        # The daemons go first, the newer one first, each only by its own
        # pid file and name; then the directory and the name.
        self.assertEqual(calls.splitlines(), [
            "ip netns attach kvmdns0 CELL",
            f"ip netns exec kvmdns0 sh -c {AVAHI_START} net_host_link "
            f"{state}",
            f"pkill -F {state}/avahi-daemon/pid -x avahi-daemon (there)",
            f"pkill -F {state}/dbus/pid -x dbus-daemon (there)",
            "ip netns delete kvmdns0"])
        self.assertIn("'kvmdns0' is down", done.stdout)
        self.assertEqual(done.stdout.split("== after\n")[1], "")

    def test_a_name_that_holds_this_machines_namespace_is_given_back(self):
        # The cell's process ended between the checks and `ip netns attach`,
        # and its number went to a process of this machine's namespace.
        done, calls = self.up_and_down(
            NETNS.replace("/proc/$4/", "/proc/$PPID/"))
        self.assertIn("== up rc 2", done.stdout)
        self.assertIn("ended before its namespace got the name", done.stderr)
        self.assertNotIn("netns exec", calls)
        self.assertEqual(calls.splitlines()[-1], "ip netns delete kvmdns0")
        self.assertEqual(done.stdout.split("== after\n")[1], "")


# Stands in for `ip netns attach|delete` in a tmpfs /run: the name is a link to
# the process's namespace.
NETNS = ('case "$1 $2" in\n'
         '"netns attach") mkdir -p /run/netns && ln -s /proc/$4/ns/net "/run/netns/$3" ;;\n'
         '"netns delete") rm -f "/run/netns/$3" ;;\n'
         'esac\n')
# A cell of its own (a process in a network namespace of its own), up, its
# config, down and what is left in the state directories after it.
UP_DOWN = ('mount -t tmpfs tmpfs /run || exit 99\n'
           'unshare --net sleep 60 & cell=$!\n'
           'own=$(readlink /proc/$$/ns/net); i=0\n'
           'while [ "$(readlink /proc/$cell/ns/net)" = "$own" ]; do\n'
           '    i=$((i + 1)); [ $i -lt 100 ] || exit 98; sleep 0.05\n'
           'done\n'
           'echo "== cell $cell"\n'
           'bash "$0" up avahi "$1" "$2" "$cell" "$3"; echo "== up rc $?"\n'
           'echo "== config"; cat "/run/net_host_link_avahi/$1/avahi-daemon.conf"\n'
           'bash "$0" down "$1"; kill $cell\n'
           'echo "== after"\n'
           'find /run/net_host_link /run/net_host_link_avahi /run/netns -mindepth 1 2>/dev/null\n'
           'exit 0\n')
AVAHI_START = ('mount --bind "$1/dbus" /run/dbus && mount --bind '
               '"$1/avahi-daemon" /run/avahi-daemon && dbus-daemon --system '
               '--fork && avahi-daemon --daemonize '
               '--file="$1/avahi-daemon.conf"')


if __name__ == "__main__":
    unittest.main()
