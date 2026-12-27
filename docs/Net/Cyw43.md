# CYW43439 WLAN driver

## Purpose

`Cyw43Raw` brings up an Infineon/Cypress CYW43439 WLAN chip and runs the software TCP/IP stack
(`Kvasir::Net::NetStack`) on top of it, exposing the same application API as
[`W5500Raw`](W5500Raw.md) so that application code compiles unchanged against either. It
supports station mode (WPA2-PSK or open) and access-point mode. `Kvasir::CYW43::Ll` underneath
it is a self-written implementation of the WHD/SDPCM host protocol — backplane access,
firmware/NVRAM/CLM download, SDPCM framing, CDC ioctls and iovars, the BDC data path and async
events — written against the CYW43439 datasheet and the observable behaviour of the reference
drivers, supporting only what this stack needs.

Sources: `kvasir_devices/src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp` (bring-up state machine, join, AP mode) and
`kvasir_devices/src/kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp` (gSPI/SDPCM low level).

## Key types / API

```cpp
template<typename Clock_, typename Spi, typename Cs, typename Pwr, typename Irq,
         typename Config_>
struct Cyw43Raw {
    using Config = Config_;
    using Clock  = Clock_;
    using Ll     = Kvasir::CYW43::Ll<Clock, Spi, Cs, Irq>;
    using Stack  = Kvasir::Net::NetStack<Clock, Config>;
    using Traits = Kvasir::Net::net_traits_of_t<Config>;

    using UdpSocket   = Kvasir::Net::UdpSocket<Stack>;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;
    static constexpr std::size_t TcpPoolSize = Stack::TcpPoolSize;

    Stack                      stack;   // takes the key
    Kvasir::Net::HostContext<Traits>&  host{stack.host};
    Kvasir::Net::TxStagingRing<Traits> txStage{};
    Ll                         ll{};

    explicit Cyw43Raw(Kvasir::Net::SecretKey key);   // the stack's 128-bit secret (Isn.hpp)

    void poll();                     // bring-up + service; call every loop iteration
    bool ready() const;

    // Every configuration call returns `Result` - std::expected<void, ConfigError> -
    // so a refusal says WHICH field was wrong. `describe(e)` turns one into text.
    using Result = std::expected<void, ConfigError>;

    enum class Mode : std::uint8_t { station, accessPoint };
    struct StationConfig     { std::string_view ssid, passphrase; };
    struct AccessPointConfig { std::string_view ssid, passphrase;
                               Kvasir::Net::Ipv4Address ip; Kvasir::Net::SubnetMask subnet;
                               Kvasir::Net::Ipv6Address v6; std::uint32_t channel; };

    // WiFi credentials are runtime-only, never in Config or build flags.
    // `configure_*` stores without starting; `start_*` / `connect` also start.
    Result configureStation(StationConfig const&);
    Result configureAp(AccessPointConfig const&);
    Result connect(StationConfig const&);        // on a network: left 300 ms later, so that a reply gets out
    Result connect();                            // rejoin the last credentials
    Result connect(std::string_view ssid, std::string_view passphrase = {});
    Result startAp(AccessPointConfig const&);
    Result startAp();                           // from the stored configuration
    Result startRole(Mode);
    void   disconnect();

    Mode             mode() const;
    Status           status() const;   // off/starting/loading/configuring/idle/…
    JoinError        joinError() const;
    std::string_view network() const;  // the SSID joined, or served
    // The two roles' identities, readable whichever role is running - a page
    // served by one has to name the other. `network()` cannot do that.
    std::string_view staNetwork() const;
    std::string_view apNetwork() const;
    Kvasir::Net::Ipv4Address apAddress() const;
    void             led(bool on);     // WL_GPIO0 on the wifi chip

    // Scanning. See "Scanning" below.
    Result                       startScan();
    bool                         scanning() const;
    std::span<ScanResult const>  scanResults() const;
    Instant<Clock>               scanCompletedAt() const; // not set: no sweep ended yet
    std::uint16_t                scanHeard() const;       // results before dedup
    std::uint16_t                scanHidden() const;      // of those, unnamed
    std::uint16_t                scanGeneration() const;  // bumped when a sweep ends
    bool                         scannedOnce() const;

    UdpSocket   openUdp(std::uint16_t port);
    bool      tcpListen(std::uint16_t port);
    TcpStream accept(std::uint16_t port);
    TcpStream connectTcp(Kvasir::Net::IpAddr ipAddr, std::uint16_t port);
    bool      joinMulticast(Kvasir::Net::IpAddr group);
    bool      leaveMulticast(Kvasir::Net::IpAddr group);
};
```

Low-level entry points worth knowing (`Kvasir::CYW43::Ll`):

```cpp
std::uint32_t readTestRegSwap();                                   // must read 0xFEEDBEAD
template<std::unsigned_integral T> T    readReg (Func fn, RegisterAddress auto reg);
template<std::unsigned_integral T> bool writeReg(Func fn, RegisterAddress auto reg, T val);
template<std::unsigned_integral T> T    readBackplane (std::uint32_t addr);
template<std::unsigned_integral T> void writeBackplane(std::uint32_t addr, T val);
bool downloadBlock(std::uint32_t dest, std::span<std::uint8_t const> block);  // ≤ 64 B
bool disableCore(Core), coreIsUp(Core);  void resetCore(Core);     // Core::arm, Core::socsram

bool doIoctl(IoctlKind kind, Wlc cmd, std::size_t len, std::uint32_t iface = 0,
             std::span<std::uint8_t> out = {});
template<std::convertible_to<std::uint32_t>... Vs> bool iovar  (std::string_view, Vs...);
template<std::convertible_to<std::uint32_t>... Vs> bool iovarOn(std::uint32_t iface,
                                                                std::string_view, Vs...);
bool iovar(std::string_view var, std::span<std::byte const> data);
bool getIovar(std::string_view var, std::span<std::uint8_t> out);
bool setIoctl(Wlc cmd, std::uint32_t val);
bool setIoctlOn(std::uint32_t iface, Wlc cmd, std::uint32_t val);
std::uint8_t* ioctlBuffer();                                         // payload staging area

RxPacket pollPacket(std::span<std::uint8_t> ext = {});             // none/control/event/data
bool     sendEthernet(std::uint8_t itf, HeadroomBuffer auto& frame);   // zero-copy TX
EventSink onEvent; DataSink onData;                                // bound by Cyw43Raw
static constexpr std::size_t txHeadroom = 4 + 12 + 2 + 4;          // 22 bytes
```

## How it works

### Bring-up sequence

`poll()` is one switch over `enum class State` with 35 states. In order:

1. **`powerOff`** — drive `Pwr` (WL_REG_ON) low and call `Spi::holdDataLow()` if the transport
   provides it. Wait 20 ms, or longer after a repeated restart (its backoff, see `restart()`
   below).
2. **`powerUp`** — drive `Pwr` high, record `startupT0`, go to `testPattern` after 250 ms.
3. **`testPattern`** — `ll.readTestRegSwap()` must return `0xFEEDBEAD`. Up to 50 attempts at
   1 ms intervals, then `fail` (which restarts after 1 s). On success the strap is done and
   `Spi::releaseData()` turns the line into the host-wake IRQ input.
4. **`busCfg`** — write the gSPI bus control word
   (`BusWordLength32 | BusEndianBig | BusHighSpeed | BusIntPolHigh | BusWakeUp` plus the
   response-delay and status-enable fields); this is the switch out of the boot-time 16-bit
   word mode into 32-bit little-endian operation with the interrupt on DATA. Set the F1
   response delay to `backplaneReadPad` (16), enable the error/packet interrupts, and request
   the ALP clock through `chipClockCsr`.
5. **`alpWait`** — poll `chipClockCsr` for `alpAvail`, then clear the request. 100 ms timeout.
6. **`coreInit`** — check that the ARM and SOCSRAM cores are held in reset (they come out of
   power-on that way; one that is not restarts the chip), reset SOCSRAM, and disable the
   SRAM_3 remap (`SocsramBankxIdx = 3`, `SocsramBankxPda = 0`) as the 4343x parts require.
7. **`fwDownload`** — copy `wifiFirmware` to chip address 0 in 64-byte backplane blocks, 32
   blocks (2 KB) per `poll()` so the main loop keeps running. A block the bus does not take
   (here or in `nvramDownload`) restarts the chip, and the download begins again from the first
   block; `fw_download_retries` counts it, as well as `chip_restarts`.
8. **`nvramDownload`** — copy `wifiNvram` to `RamSize - 4 - paddedLen`, then write the length
   token `((~words & 0xffff) << 16) | words` at `RamSize - 4`.
9. **`armStart`** — release the ARM core from reset and verify `coreIsUp`.
10. **`htWait`** — poll `chipClockCsr` for `HtAvail` (1 s timeout).
11. **`prepF2`** — set the SDIO host interrupt mask and the F2 watermark (32).
12. **`f2Wait`** — poll the gSPI status register for `statusF2RxReady` (1 s timeout).
13. **`ksoInit`** — Keep-SDIO-On setup: wake-till-HT-available, "cmd nodec" in the Broadcom
    card capability register, `forceHt`, `keepSdioOn` in the sleep CSR, `busUp = true`, clear
    the pad pulls, and acknowledge the spurious "data unavailable" interrupt the boot leaves
    behind.
14. **`clmLoad`** — push the regulatory CLM blob through the `clmload` iovar in 1 KB chunks,
    one per `poll()`, with the DLOAD handler-version flag plus `DL_BEGIN` on the first and
    `DL_END` on the last chunk.
15. **`clmCheck`** — read the `clmload_status` iovar; non-zero restarts the whole bring-up.
16. **`macSetup`** — read `cur_etheraddr`. The OTP-provisioned address is used when it differs
    from the Broadcom NVRAM default `00:A0:50:b5:59:5e` (which means "no MAC set"); otherwise
    `Config::mac` is written to the chip. Either way the result lands in `host.mac`.
17. **`country`** / **`countryWait`** — set country "XX"/"XX" revision −1 (worldwide), settle
    50 ms.
18. **`wifiCfg`** — antenna diversity off, then the `busConfig` iovar table (`bus:txglom 0`,
    `apsta 1`, `ampdu_ba_wsize 8`, `ampdu_mpdu 4`, `ampdu_rx_factor 0`).
19. **`startupWait`** — wait until 150 ms after power-up; events do not behave before that.
20. **`eventMask`** / **`eventWait`** — write `bsscfg:event_msgs` (a 4-byte bsscfg index plus a
    19-byte bitmap) with everything enabled except roam attempt (19), tx fail (20), radio (40),
    probe request (44), interface change (54) and probe response (71). Settle 50 ms.
21. **`up`** / **`upWait`** — `WLC_UP`, settle 50 ms.
22. **`misc`** — the `runtimeConfig` iovar table (`allmulti 1`, `pm2_sleep_ret 200`,
    `bcn_li_bcn 1`, `bcn_li_dtim 1`, `assoc_listen 10`), power save off for latency, gmode
    auto, band any. → `idle`.
23. **`idle`** — the chip is up and the role is chosen by the application: `accessPoint`
    → `apCfg`, otherwise credentials present → `joinCfg`. `pumpRx` runs here so events keep
    flowing.

The `allmulti` setting mirrors the W5500 MACRAW arrangement: the hardware filter is effectively
off so IPv6 NDP on `33:33:…` and application multicast reach the software stack, which does the
filtering.

### Station join

* **The join before is left first.** Every state that prepares a join (`joinCfg`, `pmkDelay`, `joinSsid`)
  asks `oldJoinLeft()`: when the chip still has an association that stands or an attempt that failed, it is
  told to leave (`WLC_DISASSOC`), and the next join goes on when it has said that it did - `Event::disassoc`
  - or after 500 ms (`leaveTimeout`) without that word. Given a join on top of an association, the firmware
  aborts the new authentication on some networks (`Event::auth`, status 4), completes by itself a second
  later, and begins the same again with every further join; and what it still says about a failed attempt
  a second after it (the supplicant's refusal, the access point's deauthentication) would be read as the
  next attempt's. A failed attempt is therefore left at once, not when the next one is due. A link that
  ended by itself, a chip that was restarted and a leave the chip refuses leave nothing to wait for.
* **`joinCfg`** — `ampdu_ba_wsize 8`; `WLC_SET_WSEC` = 4 (AES) for WPA2 or 0 for open;
  `bsscfg:sup_wpa`, `sup_wpa2_eapver`, `sup_wpa_tmo 2500`. 2 ms settle (`pmkDelay`).
* **`pmkDelay`** — for a protected network write the PMK: a 68-byte structure of
  `[le16 key length][le16 flags = 1][passphrase]` sent as `WLC_SET_WSEC_PMK`. Then infra mode
  1, auth 0, `mfp` (1 for WPA2, 0 for open) and `WLC_SET_WPA_AUTH` = `0x80` (PSK/WPA2).
* **`joinSsid`** — send `WLC_SET_SSID` with `[le32 length][32-byte ssid]`. `joinFlags` is
  cleared (pre-set to `joinKeyed` for an open network), and an 8 s deadline (`joinTimeout`) is armed. A
  SET_SSID the chip refuses (a reply with an error status) started no join and no event will
  end the wait: the attempt has failed at once and is retried a second later. One whose reply
  never came may have started a join, so its events still end the wait.
* **`joinWait`** — pump RX so events arrive. Association is declared only when all three flags
  are set:

  | Flag | Event |
  |---|---|
  | `joinAuth` | `Event::auth` with status 0 (status 6 is unsolicited and ignored) |
  | `joinLink` | `Event::link` with status 0 and flag bit 0 set |
  | `joinKeyed` | `Event::pskSup` with status 6 (`WLC_SUP_KEYED`) |

  Then `applyIpConfig()` derives the IPv6 link-local address from the MAC (and installs the
  static IPv4 configuration if DHCP is compiled out), `ready_ = true`, → `run`.
  A failure, a pending rejoin or the deadline sends the machine back to `pmkDelay` — after 1 s
  normally, but 10 s for `badauth`, because a wrong passphrase never recovers and hammering the
  AP is pointless. A wrong WPA2 passphrase is no `badauth`: the access point drops our second handshake
  message and says nothing, and the supplicant times out waiting for the third (`Event::pskSup`, status 8,
  reason 15) - as it does on a poor link or beside a busy access point. So the attempt has failed (`fail`),
  the log line names both causes, and the next one comes a second later.
  An authentication that times out or gets no ACK (`Event::auth` status 2 or
  5) ends nothing: the chip tries again by itself - it has been seen to authenticate ~7 ms
  later and key ~60 ms after that, where a rejoin costs a 1 s settle and a new ~3 s scan - so
  the wait goes on under the same deadline. Nor does one the chip aborts by itself (status 4): nobody
  refused us, and it is logged as an abort.
* **`run`** — `pumpRx(now, true)`, `drainTx()`, `syncLed()`, `stack.serviceFast(now)` and
  `stack.serviceSlow(now)` every 4 ms. `linkLost` (from `deauthInd`/`disassoc`/`disassocInd`
  or a link-down event) or `pendRejoin` (from a key-exchange timeout, reason 15) drops `ready_`
  and re-enters `joinSsid`. An `icvError` event - a received frame that failed its integrity
  check - ends nothing: it is counted (`integrity_errors`) and logged, and the association
  stands. The chip reports these around its own move to another access point; a join started
  on top of that move is refused while the chip associates by itself, and the link would end
  for one dropped frame. The chip maker's host driver passes the event over as well. A station
  whose keys are really gone receives nothing and is restarted by the silent-link check.
  A loss recorded while a join is being made is cleared by that join's own link-up event (also
  when that is read while the join's trigger still waits for its reply): the
  chip ends the previous association when it is given the network to join and reports that end
  after the join has begun, and the report must not end the association that follows it.
  `link_losses` counts the links that were up and ended by themselves: once each, however many
  reports the chip makes of it, when the first one is read in `run` - whichever way `run` is left
  after it - or, when it is read in the pass that completes the join, as that join becomes `run`.
  A network left with `connect()` or `disconnect()`, an association that ends before its keys (a
  wrong passphrase) and a rejoin the driver asks for are none; the end of a network that was left
  is a debug line.
  An association can also stand, be keyed and bring the station every frame addressed to it -
  and next to none of the broadcast ones. Nothing above notices: frames arrive, so the
  silent-link check is content. The replies to a DHCP client without an address come by
  broadcast, so that client is who notices: when it has asked for `Traits::dhcpSilence` (30 s)
  and nobody answered (`NetStack::dhcpSilence`, [DhcpClient](DhcpClient.md#a-network-that-does-not-answer)),
  the driver counts `dhcp_silence_rejoins`, logs `cyw43: associated and no DHCP reply - joining
  again` and takes the rejoin path. Every association that completes tells the stack
  (`NetStack::attachedAgain`), so that the client asks on it at once instead of at the end of
  a wait of up to 64 s - and so that a station which kept its lease (the chip was restarted, the
  network joined again) asks for that lease by broadcast: such a station has no exchange under
  way, and without the question it would sit on an association like that with an address and
  never know. Where nobody answers the client this is a join every 4 minutes at most, with a
  lease or without; a station with a static address never asks. The host tests cover the
  client's side (`test/net/test_dhcp_client.cpp`) and what the driver makes of the verdict
  (`test_cyw43_association.cpp`).
  `test/net/test_cyw43_events.cpp` hands the handler the chip's events one by one - these two
  rules, the three steps of a join, a link lost, the reasons a join fails - and checks what it
  makes of each. It reaches the handler through the driver's one friend, `Cyw43RawTestAccess`:
  the path of an event through the bus and what the state machine does next is
  `test/net/test_cyw43_association.cpp`'s, which runs the driver from power-on through a join, a
  loss and a recovery on a model of the chip with its data function.

`connect(ssid, passphrase)` may be called at any time: before the chip is up (the join starts
by itself once it reaches `idle`) or while associated, in which case it drops `ready_`, leaves the
network in use and re-enters `joinCfg` for the new one - also when that is the same network again.

### Roaming

On a network of several access points the firmware roams **by itself**: it picks another access
point when that looks better and reassociates. No command from the host starts it and no link-down
is reported - to the driver the link was up all along. A dozen times an hour was seen on a mesh of
five.

What a roam leaves undone is everybody else's knowledge of where the station is. Bridges and access
points forward frames for a station to where they last *heard* it - the old access point, until a
frame of the station's own has gone out through the new one. A station that roams while it has
nothing to say is unreachable until it speaks: 10 to 24 s were measured, each ended by the
station's own next frame. So the driver treats a completed roam as a moment to speak.

`Cyw43Roam.hpp` holds `RoamTracker`, which reads the chip's events about a roam and says when that
moment is; `Cyw43Raw` owns one for the running station and does what it says:

| event (firmware number) | meaning | the tracker |
|---|---|---|
| `roamPrep` (32) | "before attempting to roam" | an attempt began |
| `reassoc` (9), status 0 | the station is with another access point; the event carries its address | secured network: wait for the keys; open network: complete |
| `reassoc` (9), other status | the attempt failed | counted (`roam_failures`), nothing else |
| `bssid` (125) | "to report change in BSSID while roaming" | the address; completes an attempt that reported no `reassoc` |
| `pskSup` (46), status 6 | keyed | completes a roam that waited for it |

The numbers and the quoted words are the firmware's (`WLC_E_*`; the manufacturer's host driver lists
them: Infineon wifi-host-driver, `whd_events_int.h`). The firmware's own summary of an attempt
(event 19, "roam attempt occurred") stays masked: the reassociation reports the outcome.

When a roam is complete the driver calls `NetStack::attachmentChanged(now)` - an ARP announcement,
an unsolicited neighbour advertisement for every address, every multicast group reported again, the
DHCP lease renewed now, the routers solicited (NetStack.md) - and `NetStack::announcePresence(now)`
once more two seconds later (RFC 5227: two announcements, two seconds apart; the first
announcement of a station that has just changed its access point is the one most likely to be
lost). Addresses and connections are kept: a roam is not a link that went down, and `Tick::linkChanged`
does not fire.

* On a secured network the announcement waits for the key exchange with the new access point, since
  what is sent before the keys are in is lost. A key exchange that reports nothing for 1 s does not
  hold it; one that *fails* has its own event and ends in the rejoin path.
* An attempt that reports nothing for 10 s is given up and counted.
* A lost link (`link` down, deauthentication, disassociation) takes the rejoin path as before; it
  resets the tracker, and the join announces the address it kept by itself (`NetStack::onLinkUp`).
* Only a *running station* roams. While it joins, the same event numbers are the join's own; an
  access point gets other ones for the stations that come to it.

`Health` counts `roams` (a measurement, not a report: it does not make the change reporter speak)
and `roam_failures`; the stack counts `attachment_changes`. The log has `cyw43: roam begins`,
`cyw43: reassociated with <address>` and `cyw43: roamed to <address> - announcing` at debug level.

`test/net/test_cyw43_roam.cpp` reads the events off the wire through `Ll::parseSdpcm` and drives
the tracker through every path above; `test_attachment_change.cpp` checks what the stack sends. The
wiring between the two - `Cyw43Raw::onRoamEvent` and `serviceRoam` - is
`test_cyw43_association.cpp`'s: the events off the bus, the announcement on the air, twice. On a
board `drv.roams` and `net.attachment_changes` have to move together.

### Access-point mode

AP traffic runs on **bsscfg 1** (`apItf`), and `dataItf_` selects which interface's data frames
the stack accepts.

* **`apCfg`** — `ampdu_ba_wsize 2`; `bsscfg:ssid` carrying `[le32 bsscfg index][le32 length]
  [32-byte ssid]`; `WLC_SET_CHANNEL`; `bsscfg:wsec` (4 = AES, 0 = open) and `bsscfg:wpa_auth`
  (`0x84` = WPA|WPA2 PSK) on interface 1; `mfp 0`. 3 ms settle — the radio needs a moment
  before it accepts the PMK.
* **`apPmk`** — the same 68-byte PMK structure, this time addressed to interface 1; gmode 1,
  `2g_mrate 22` (11 Mbit multicast rate), DTIM 1; then `bss 1` brings the BSS up. 100 ms
  settle.
* **`apStart`** — install the static configuration: `host.ip`, `host.subnet`,
  `host.gateway = Gateway{apIp_}`, the link-local address from the MAC, and, when an IPv6
  address was given, `host.v6Global` plus **a join of its solicited-node multicast group** so
  stations can resolve the AP by Neighbor Solicitation. Both DHCP clients are disabled
  (`stack.dhcpClient.enabled = false`, `stack.dhcpv6.enabled = false`) because this device *is*
  the server. `dataItf_ = apItf`, `ready_ = true`.
* **`apRun`** — same servicing as `run`, minus the rejoin logic: a deauth here just means a
  client left - a debug line, no loss of the station's (`linkLost`, `link_losses`). Nor does the stack's silent-link watch run here (`stack.watchSilence(false)` at
  `apStart`; [NetStack](NetStack.md#the-silent-link)): no station talking is this role's normal
  state. A station's `run` switches it on again, and there frames out with nothing in and the
  access point's network silent when asked restart the chip (`restart()`, then the rejoin). The
  chip itself is asked in either role ([below](#a-chip-that-says-nothing)).

Pair AP mode with [`DhcpServer`](DhcpServer.md), [`Dhcpv6Server`](Dhcpv6Server.md) and the
router advertiser. Two things learned the hard way and encoded in the components: **a router
must join `ff02::2`** (all-routers) or Router Solicitations never arrive — `RouterAdvertiser::
start` does this — and **a statically assigned IPv6 address must join its solicited-node
group** or stations cannot resolve it — `startAp` does this.

### A chip that says nothing

The bus has no acknowledge. A chip whose supply dipped, or whose firmware died, takes whatever it is
given and never says another word - and a join given to it looks like a join to a network that is not
there: no event, 8 s, the next attempt, six of them before the chip is restarted. `watchChip` tells the
two apart, in every state from `idle` on (before it each configuration step is a question of its own):

* every frame with a valid header is a word of the chip (`Ll::heard_`);
* a chip that has said nothing for 2 s (`askAfter`) is asked its address, a reading that sets nothing;
* an ioctl without a reply - this question or any other - is counted, and the next frame of any kind
  ends the count. **Two in a row** (`Ll::silentAfter`) and the chip is `silent`: from there no ioctl is
  sent or waited for, so a pass of `poll()` lasts at most the two waits, 1 s, and not one more for every
  setting of a preparation;
* without credit no question can be sent. A chip that neither grants any nor says anything for 4 s is
  silent as well. That is how a chip without power ends: it is never ready for a frame (`F2 not ready`
  in the log), and the attempts use up the credit there is.

Then it is restarted, with a warning in the log, and counted in `chip_silent_restarts` and
`chip_restarts`: 3 to 4 s after its last word, or 1 s into a preparation. **One lost reply restarts nothing**:
the next question is answered. Neither does a network that is absent or refuses the passphrase, for there the chip answers.
A chip that stays silent, or falls silent at every join, is restarted for as long as it takes, with the
backoff of `restart()`; `silentRestarts()` tells a supervisor that gives a station a time to join that
nobody was looking for the network until then.

`test/net/test_cyw43_association.cpp` has each of these on the model (`Firmware::fallSilent`,
`silentJoins`, `losePower`).

### Low-level bus layer

* **gSPI command word** — direction, address-increment, function (bus/backplane/wlan), a
  17-bit address and an 11-bit length, packed into 32 bits. The chip boots in 16-bit word mode,
  so the first accesses use `writeSwapped()`/`swap16x2` until `busCfg` switches to 32-bit
  little-endian.
* **Buffers** — one contiguous `[16 pad][4 command][2048 payload]` array, so a read with
  response delay receives pad+data and the data lands exactly at `payload()`. A separate small
  `regRaw` buffer serves single-register transfers, so register access can never clobber a
  frame being built or parsed.
* **Backplane window** — `setWindow` writes only the address bytes that actually changed;
  reads need `backplaneReadPad` (16) dummy bytes and transfers must stay within a 64-byte
  block.
* **SDPCM** — 12-byte header with `frameSize` and its complement, a sequence number, a channel
  (0 control, 1 event, 2 data) and a header length. Flow control and TX credit come back in
  bytes 8 and 9 of every received header; `haveTxCredit()` gates all transmits. The frame size
  is checked against its complement and against the bytes the F2 read delivered (the status
  word's packet length): `parseSdpcm` takes those bytes as a span and refuses a frame that
  claims more (`fuzz_cyw43_control` found it parsed to the claimed size, over the buffer's old
  contents).
* **CDC ioctls** — a 16-byte header (command, length, flags with a 16-bit request id and the
  interface index) followed by the payload staged at `ioctlBuffer()`. `ioctlWait` polls for the
  matching request id for up to 500 ms and dispatches any events and data frames that arrive
  in the meantime through `onEvent`/`onData` — which is how the driver keeps receiving while a
  blocking ioctl is in flight. A reply may carry no payload at all (WLC_UP, WLC_DOWN): a frame
  of exactly the SDPCM and CDC headers, which the control parser must take as a reply
  (`test/net/test_cyw43_ll_control.cpp`; with `>=` in its bound both ioctls timed out on every
  boot). A timeout names the command (`ioctl cmd 2 timeout`) or the iovar. A reply with an
  error status (a negative BCME code: -5 BCME_NOTDOWN, -23 BCME_UNSUPPORTED - the vendor's
  numbers, as Linux's brcmfmac driver names them in its error table, fwil.c) makes the call return
  false and is counted once, in `ioctl_failures`, where the reply is read; a caller logs it
  but does not count it again.
* **Events** — channel 1 frames are 802.3 frames with the Broadcom ethertype `0x886c` and OUI
  `00:10:18`; the event message sits 24 bytes in and yields flags, type, status, reason and
  interface.
* **Zero-copy transmit** — `sendEthernet(itf, frame)` takes any `HeadroomBuffer` (the stack's
  `Packet` models it), checks `headroom() >= txHeadroom` (22 bytes: 4 command + 12 SDPCM + 2
  pad + 4 BDC) and enough tailroom for the 4-byte alignment, builds all headers inside the
  packet and writes straight out of it. On failure the window is restored so the caller can
  retry the same buffer.
* **Receive** — `pollPacket` returns early unless the IRQ pin is asserted or a packet was
  already known to be pending, acknowledges the gSPI interrupt, reads the pending length from
  the status register, and reads the frame either into the internal payload area or into a
  caller-supplied 4-aligned buffer (`readBytesInto`) — the latter is how `Cyw43Raw::pumpRx`
  lands a frame directly in a pool packet, at `RxBusOffset = 32` so the bus headers stay in
  front of the Ethernet frame.

## How to use it

An application's configuration for the radio:

```cpp
struct WifiNetTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::size_t tcpConnections = 20;
    static constexpr std::size_t packetPoolSize = 32;
};

// WiFi credentials are NOT part of this config.
struct NetCfg {
    using Traits = WifiNetTraits;
    static constexpr MacAddress mac = "de:ad:be:ef:00:02"_mac;  // fallback
    static constexpr std::string_view hostname = "rp2350-cyw43";
    static constexpr DhcpIpConfig     ipConfig{};
    static constexpr bool             enableDhcpv6 = true;
};

using WifiSpi = Kvasir::CYW43::PioSpi<Clock, HW::WifiSpiConfig>;
using Eth     = Cyw43Raw<Clock, WifiSpi,
                         HW::Pin::wl_cs,     // chip select (manual)
                         HW::Pin::wl_on,     // WL_REG_ON power
                         HW::Pin::wl_data,   // host-wake IRQ (shared DATA pin)
                         NetCfg>;

inline void netLed(Eth& eth, bool on) { eth.led(on); }   // board LED is WL_GPIO0
```

Both roles, in the application's `main`. Configuring is not starting: both are set up front
so either can be started later (from an admin port, say), and only one is brought up now.

```cpp
[[clang::no_destroy]] static Eth eth{HW::harvestEntropy()};

// Credentials programmatically, never in config or a build flag.
auto const staCfg = eth.configureStation({.ssid = "example-net", .passphrase = "example-passphrase"});
auto const apCfg  = eth.configureAp({.ssid       = "example-ap",
                                     .passphrase = "example-ap-pass",
                                     .ip         = "192.0.2.1"_ip,
                                     .subnet     = "255.255.255.0"_subnet_mask,
                                     .v6         = Ipv6Address{"2001:db8:1::1"}});
if(!staCfg) { UC_LOG_E("bad station config - {}", Eth::describe(staCfg.error())); }

auto const role = eth.startRole(Eth::Mode::station);
while(true) { eth.poll(); /* … */ }
```

The address servers an access point needs are not started here. An application-side policy
object follows `eth.mode()` and starts and stops them itself, because a DHCP server left running on a network we merely joined would hand out
leases for somebody else's subnet.

### Keeping the networks between two boots

The driver holds what it was given until the next reset. `Cyw43StoredNetworks.hpp` is how a firmware
keeps it longer, and how a board gets its first network: `StoredNetworks` - the station's network and
the access point's - as the payload of one cell of the SDK's `CellStore`, in two flash sectors of their
own (`StoredNetworks::flashOffset`, `flashSectors`).

```cpp
using Networks = Kvasir::Flash::CellStore<
  Kvasir::Flash::Region<StoredNetworks::flashOffset, StoredNetworks::flashSectors>, StoredNetworks>;

StoredNetworks stored{};
if(Networks::load(stored) && stored.station.present()) {
    eth.connect(stored.station.ssidView(), stored.station.passphraseView());
}
```

`tools/cyw43_networks.py hex --wifi-credentials FILE --out PATH` writes the same two sectors as an Intel
hex, from a file only its owner can read (its own help says how it is written). Flashed once through a
debug probe, the cell is there for every firmware that takes layout and place from this header: a new
build, or another firmware on the board, finds the networks the last one had. The tool prints no value,
and neither should a firmware. The flash is no secret store: whoever has the board can read the cell, as
could anybody holding an image with the passphrase built in - but images and build trees get copied.

### Changing network, and what stops being true when you do

`connect()` to a **different SSID** throws away the current addressing — the IPv4 lease, the
gateway, the subnet mask, every IPv6 address, and the DHCPv4/DHCPv6 clients' idea that they
are bound. `connect()` to the **same** SSID keeps it, which is what a lease is for and what
makes a flapping link cheap. The question is asked once more when a join completes, against the
network the addresses came from: a network that `configureStation()` stored while the station was
joined is met at the next join - a `connect()` without a name, or a lost link - and drops the old
addresses there. After a lost link what is given now is compared with what was joined, name and
passphrase (`joinedAsGiven()`): another network, or another passphrase for the same one, is joined
with its own security and key set first (`State::joinCfg`), not with what the chip still holds of
the one before.

That distinction is load-bearing and it was missing. `switchRole()` had always torn the
addressing down, with a comment saying why; an SSID change within station mode did not, and
the two drifted apart unnoticed because the failure is silent rather than loud. Told to join a
new access point, the board associated with it perfectly, kept the previous network's IPv4
lease and the previous network's SLAAC prefix, reported `net status: IPV4 + IPV6`, and was
reachable from nowhere at all. On the wire it looks like a working device; only the address
gives it away.

Clearing the addresses alone is not sufficient, which is the other half of the trap: the DHCP
clients still hold their leases and still believe they are bound, so they will not ask again
until those leases expire and the cleared address never returns. `forgetAddressing()` does
both, and is what both paths now call.

The healthy sequence in the log is `joining "X"` → `link down` → `associated` →
`net status: LINK (no address)` → `DHCP lease: <new address>`. **If `DHCP lease:` names an
address from the network you just left, this is the bug.**

### Scanning

An escan is **not a state of the driver**. It is a request the firmware answers with a stream
of async events and then a completion event, so it rides alongside whatever the radio is
already doing rather than interrupting it — which is what lets an access point offer a
"rescan" button without dropping the station that pressed it. The chip does go off-channel
while it sweeps, so beacons pause; that is a brief gap, not a teardown.

```cpp
if(auto const started = eth.startScan(); !started) {
    UC_LOG_D("scan refused - {}", Eth::describe(started.error()));   // radioNotReady
}                                                                    // or scanInProgress
// later, once scanning() goes false:
for(auto const& network : eth.scanResults()) {
    UC_LOG_D("{} {} dBm ch{} {}", network.name(), network.rssi, network.channel,
             Kvasir::CYW43::describe(network.security));
}
```

`startScan()` refuses rather than queues: a caller told `scanInProgress` should show what
the last scan found, not stack a request up behind a sweep already covering the same air.
Results are deduplicated by **name**, not by BSSID — a network with three access points is
one choice to a person and three rows to the radio — with the strongest signal winning, and
sorted strongest first.

**Report `scanHeard()` and `scanHidden()` alongside the table, not just its size.** Where the
only 2.4 GHz network in range is the one already joined, spread across channels 1, 6 and 11,
among access points that suppress their SSID, an entirely correct scan says "1 network",
which is indistinguishable from a broken parser. `scanHeard()` (every result before deduplication)
and `scanHidden()` (those that declined to give a name) turn the same answer into "1
network, 22 access points heard, 4 unnamed", which is legible. `ScanParse` exists for the
same reason — `hidden` and `malformed` used to be one `nullopt`, and only the second is a
defect.

**Watch `scanGeneration()`, never `scanning()`, to notice that the table changed.** It is
bumped once per completed sweep. The tempting alternative - poll `scanning()` and act on the
1 → 0 edge - fails on real air: a sweep takes about a second, so any poller slower than that
routinely never observes `scanning() == true` and misses the edge entirely. A web page that
polled this way showed a live count of three networks above a dropdown listing one. A generation number is a value rather than an event, so it cannot be missed however the
two clocks line up. `scannedOnce()` is `scanCompletedAt().set()`: not `scanGeneration() != 0`,
a 16-bit count that is back at 0 after 65,536 sweeps and then read "never scanned"
(`test_cyw43_events`), and not a comparison against a default-constructed `time_point` - a
clock that starts at zero makes a sweep completing at t=0 look like one that never happened.

Remember the chip is **2.4 GHz only**. A laptop standing beside the board will list networks
this radio cannot see, and that difference is not a bug to chase — check against a
2.4 GHz-only view (`nmcli dev wifi list` filtered to channels 1-13) before suspecting the
scan. `maxScanResults` (16) bounds the table; past that the weakest is
displaced, so a full table holds the sixteen worth showing rather than the sixteen that
answered first. A sweep whose completion event never arrives is ended after `scanTimeout`
(8 s) and counted in `scan_timeouts`.

The parsing lives in `Cyw43Scan.hpp` and touches no hardware, because every byte of an escan
result arrived in a beacon from a device nobody here controls — the lengths and offsets
inside it included. It is unit-tested on the host under ASan and UBSan
(`test/net/test_cyw43_scan.cpp`), which is the only place malformed beacons can be arranged
on demand. `Security` reports the strongest scheme the beacon advertises (`open`, `wep`,
`wpa`, `wpa2`) from its RSN and WPA information elements, and SSIDs are sanitised to
printable ASCII on the way out — they reach log lines and, in a provisioning portal, an HTML
page.

## Invariants & gotchas

* **The DATA line is the gSPI-vs-SDIO mode strap.** The chip samples it on the WL_REG_ON
  rising edge and it must be *actively driven low* to select gSPI — the chip has an internal
  pull-up, so a pad pull-down loses. `poll()` calls `Spi::holdDataLow()` in `powerOff` and
  `Spi::releaseData()` only after the test pattern reads back, once the line takes over
  host-wake IRQ duty. Get this wrong and the chip straps SDIO and answers garbage, which looks
  like half a dozen different hardware faults.
* **The SPI sampling program is chosen at compile time from the bit rate.** The transport, not
  this driver, decides: `PioSpi` picks "sample at the falling edge" when a bit period covers the
  chip's ~17 ns clock-to-output round trip (+ 3 ns) and "sample on the high phase" when half a
  period does, and `static_assert`s away the rates where neither does. See
  [Cyw43PioSpi](Cyw43PioSpi.md).
* **A router must join `ff02::2`** or it never receives Router Solicitations
  (`RouterAdvertiser::start` handles this).
* **A statically assigned IPv6 address must join its solicited-node group**
  (`addr.solicitedNode()`) or peers cannot resolve it by Neighbor Discovery. `startAp` does
  this for the AP's own address; any other static address must do it explicitly.
* Everything in `Ll` is blocking but bounded: an SPI operation that stands still ends after 20 to 40 ms,
  an ioctl has 100 ms to get sent and 500 ms for its response, with one look after each of these times
  in case an interrupt took them. `poll()` is only non-blocking in the sense that the *state
  machine* never spins — a single call can still occupy the CPU for hundreds of microseconds,
  and pathologically for hundreds of milliseconds (see the limitations).
* `Traits::packetHeadroom` must be at least the worst stack header (Ethernet + IPv6 + TCP = 74)
  plus `Ll::txHeadroom` (22). The default 96 fits exactly; reducing it makes `sendEthernet`
  return false forever and transmit stops silently.
* Credentials are held in the driver (32-byte SSID, 64-byte passphrase) and are runtime-only by
  design — never put them in `Config` or in build flags.
* Transmit is bounded too: `drainStaged` hands the staged frames to the chip while it grants
  bus credit, and a staged frame that cannot leave for 2 s is counted in `tx_credit_stalls` and
  answered with `restart()` - the firmware stopped granting credit, and only an inbound frame
  reopens it. The fault `send_ok_lost` withholds that credit, one count per stall
  ([FaultInjection](FaultInjection.md); `test/net/test_cyw43_transmit_stall.cpp`). The bound
  belongs to one link: it starts over where a link comes up (a station associated, an access
  point serving), so an outage before it - a rejoin, a restart, a role switch - is not counted
  as credit withheld. It was: a station back after 3 s without its access point, whose first
  pass found frames waiting and no credit yet, had its chip restarted at once
  (`test/net/test_cyw43_association.cpp`, the harness's `Firmware::creditWindow`).
* `restart()` clears the low-level state (`window`, sequence, credit, flow control) and the TX
  staging ring; anything that fails during bring-up funnels through it. It backs off: the first
  restart keeps the chip off the plain 20 ms, each one that follows before the chip came up
  again (a station associated, an access point serving) 200 ms, then 400, 800, ... up to 10 s,
  counted in `restart_backoffs`. `test/net/test_cyw43_restart.cpp` runs steps 1-9 on a model of
  the chip (`Cyw43Harness.hpp`): the download byte for byte, a refused block, the backoff.
* One instance only. The chip's registers, the PIO state machine and the firmware image are all
  singletons in practice, and the driver is non-copyable and non-movable.
* An SDPCM header whose lengths cannot be right - a size its complement does not agree with, past
  the bytes read or below 12, a header length or an event's data offset outside the frame - drops
  the frame and is reported in `sdpcm_bad_headers` (`health()` folds the low level's count in,
  `test/net/test_cyw43_restart.cpp`). When an ioctl times out, look there before suspecting the
  chip.
* A frame on the event channel that carries no event is not one of them. The chip sends two after
  its start, before the host has sent anything, and more while the host transmits: sequence, length
  and complement right, the bare 12-octet SDPCM header (an event's is padded, 14 octets and more),
  256 octets in all, and behind the header octets that mean nothing. Its credit was above the one of
  the frame before in every case seen under load, so it seems to exist to hand credit back - an
  inference, no document says so. `parseSdpcm` takes the credit and drops the rest, as the vendor's
  driver does, and counts it in `eventless_frames`: a measurement, no malfunction
  (`test/net/test_cyw43_ll_control.cpp`).

## Known limitations

* **Roaming is the firmware's decision.** The driver neither starts a roam nor holds one back (the
  firmware's roaming is not switched off, its trigger and delta are not set): it reacts to what the
  chip reports. After a roam the lease
  is renewed, not probed for (RFC 4436), and an address DHCPv6 assigned is announced and asked
  about with a CONFIRM (RFC 8415 section 18.2.12, [Dhcpv6Client](Dhcpv6Client.md)).
* once seen not to answer a ping, with the link-local address
  answering. The driver then set no on-link prefix for it, so every reply to a global address was
  dropped on the way out; it does now, and `test_cyw43_association.cpp` pings both addresses from a
  station of the access point. Not yet repeated on a board.
* Station and AP are mutually exclusive at runtime here even though the firmware is configured
  with `apsta 1`; `mode_` picks one and `dataItf_` follows it.
* Scanning exists (see above); not there: WPA3/SAE, enterprise (802.1X)
  authentication and WPS. The supplicant used is the chip's own (`bsscfg:sup_wpa`). A scan can
  therefore list a WPA3-only network that `connect()` will then fail to join.
* A scan reports what a beacon *advertises*, which is not what a join will *negotiate*. The
  information elements are read for the key-management scheme only; no cipher, PMF or
  enterprise detail is parsed.
* 2.4 GHz only (a CYW43439 property), and power save is switched off for latency, so idle
  current is high.
* The host-wake IRQ line is polled (`irqAsserted()` reads the pin), not used as an interrupt
  source; RX latency is bounded by the `poll()` rate.
* Firmware, NVRAM and CLM are vendor blobs from the cyw43-driver distribution
  (`Cyw43Firmware.hpp`); they run *on the WLAN chip* and cannot be self-written. They add
  several hundred kilobytes to the image and roughly a second to every cold start.
* The blobs are **not part of this repository**, and they are under the cyw43-driver's own
  licence, not MIT: see [NOTICE](NOTICE.md) before shipping an image that carries them. A
  build that uses the radio calls `kvasir_cyw43_firmware()` (`cmake/cyw43_firmware.cmake`)
  and links its target `kvasir::cyw43_firmware`: it fetches the cyw43-driver at a pinned tag
  (the cache variable `KVASIR_CYW43_DRIVER_TAG`) and at configure time runs
  `tools/cyw43_blob_to_header.py` over the driver's `firmware/` headers, writing
  `<kvasir_cyw43_firmware/Cyw43CombinedImage.hpp>` and `Cyw43NvramImage.hpp` into the build
  tree; `Cyw43Firmware.hpp` includes those. Offline, `FETCHCONTENT_SOURCE_DIR_CYW43_DRIVER`
  points the fetch at a local cyw43-driver checkout of that tag.
* The blobs are **not** included as vendor C. Those headers declare their arrays with an
  alignment attribute and give their lengths as macros, so including them would put
  `CYW43_RESOURCE_ATTRIBUTE`, `CYW43_WIFI_FW_LEN` and `CYW43_CLM_LEN` into every translation
  unit that wanted a blob. The generated headers declare the same bytes as
  `constexpr std::array<std::uint32_t, N>` packed low byte first — 4-aligned because of what
  the type is, with the lengths as constants — and the script's `--check` reports whether a
  directory's headers still hold the inputs' words. `wifiFirmware()`, `wifiClm()` and
  `wifiNvram()` are the byte views; `wifiFirmwareBytes`, `wifiClmBytes` and `wifiNvramBytes`
  are the sizes and stay `constexpr`.

## See also

* [Cyw43PioSpi](Cyw43PioSpi.md) — the half-duplex PIO transport (on `Pio::StateMachine`) and the queued-master adapter.
* [Drivers](Drivers.md) — the contract this driver implements.
* [W5500Raw](W5500Raw.md) — the wired driver with the identical application API.
* [DhcpServer](DhcpServer.md), [Dhcpv6Server](Dhcpv6Server.md) — the AP-mode companions.
* [TcpConnectionPool](TcpConnectionPool.md) — connection pooling on top of `accept()`.
* [Packet](Packet.md), [TxStagingRing](TxStagingRing.md) — the zero-copy buffers whose
  headroom `sendEthernet` writes into.
* [RouterAdvertiser](RouterAdvertiser.md) — the `ff02::2` requirement in AP mode.
