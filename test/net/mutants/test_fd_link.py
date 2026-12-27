"""Mutants the test `test_fd_link` has to notice (tools/net_mutate.py).

Not among them, because no test can tell it from the original: a second transmit() in poll() before the
services run - what it sends early, the transmit at the end of the same pass would have sent.
"""

MUTANTS = [
    {
        'name': 'the link-local address is there before its test',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''        host.mac    = mac ? *mac : Config::mac;''',
        'new': '''        host.mac    = mac ? *mac : Config::mac;
        host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(host.mac);''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'oversize not checked',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            if(length > maximumFrameBytes) {
                ++health_.rxOversize;
                continue;
            }
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'read cuts at the frame size',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''auto       packet = host.pool->allocate(readBytes);''',
        'new': '''auto       packet = host.pool->allocate(maximumFrameBytes);''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'runt not checked',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            if(length < ethernetHeaderBytes) {
                ++health_.rxRunts;
                continue;
            }
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'a refused frame is dropped',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''                if(wouldBlock(errno)) {
                    ++health_.txRefused;
                } else {
                    descriptorFailed();
                }
                return;''',
        'new': '''                if(wouldBlock(errno)) {
                    ++health_.txRefused;
                    txStage.pop();
                } else {
                    descriptorFailed();
                }
                return;''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'full ring reported as taken',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''        if(txStage.push(std::move(frame))) { return true; }
        ++health_.stageDrops;
        return false;''',
        'new': '''        if(txStage.push(std::move(frame))) { return true; }
        ++health_.stageDrops;
        return true;''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'failure does not tell the stack',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''        ready_ = false;
        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
        stack.onLinkLost(Clock::now());
    }

    void receive''',
        'new': '''        ready_ = false;
        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
    }

    void receive''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'end of stream ignored',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            if(length == 0) {''',
        'new': '''            if(length == 0 && false) {''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'no receive drop',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            if(faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
                ++health_.rxInjectedDrops;
                continue;
            }
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'no transmit drop',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++health_.injectedDrops;
            return true;
        }
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'receive batch unbounded',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''for(int frames = 0; frames < receiveBatchFrames; ++frames) {''',
        'new': '''for(int frames = 0; frames < 1000 * receiveBatchFrames; ++frames) {''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'detach keeps staged frames',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            ready_ = false;
            health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
            stack.onLinkLost(Clock::now());''',
        'new': '''            ready_ = false;
            stack.onLinkLost(Clock::now());''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'detach does not tell the stack',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            ready_ = false;
            health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
            stack.onLinkLost(Clock::now());''',
        'new': '''            ready_ = false;
            health_.stageLost += static_cast<std::uint32_t>(txStage.clear());''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'wait ignores a writable descriptor',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''static_cast<short>(POLLIN | (txStage.empty() ? 0 : POLLOUT))''',
        'new': '''static_cast<short>(POLLIN)''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'wait always asks for writable',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''static_cast<short>(POLLIN | (txStage.empty() ? 0 : POLLOUT))''',
        'new': '''static_cast<short>(POLLIN | POLLOUT)''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'down link still opens sockets',
        # the application API of every driver (LinkDriverBase)
        'file': 'src/kvasir/Net/LinkDriver.hpp',
        'old': '''        if(!self().ready()) { return UdpSocket{BindFailure::notReady}; }''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'pool packet not shrunk',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''                packet.shrink(length);
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'attach ignores the given address',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''host.mac    = mac ? *mac : Config::mac;''',
        'new': '''host.mac    = mac ? Config::mac : Config::mac;''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'no transmit after the services',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''        // After the services, so that what this pass answered leaves in this pass.
        transmit();
    }''',
        'new': '''        // After the services, so that what this pass answered leaves in this pass.
    }
    void flushForTest() { transmit(); }''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'read frames not shown',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            observer(into.first(length), Direction::in);
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'written frames not shown',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            observer(bytes, Direction::out);
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'read frames shown as written',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''observer(into.first(length), Direction::in);''',
        'new': '''observer(into.first(length), Direction::out);''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'read frames shown only when delivered',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            observer(into.first(length), Direction::in);
            if(length > maximumFrameBytes) {
                ++health_.rxOversize;
                continue;
            }
            if(length < ethernetHeaderBytes) {
                ++health_.rxRunts;
                continue;
            }
''',
        'new': '''            if(length > maximumFrameBytes) {
                ++health_.rxOversize;
                continue;
            }
            if(length < ethernetHeaderBytes) {
                ++health_.rxRunts;
                continue;
            }
            observer(into.first(length), Direction::in);
''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'detach drops the staged frames uncounted',
        'file': 'src/kvasir/Net/drivers/Linux/FdLink.hpp',
        'old': '''            ready_ = false;
            health_.stageLost += static_cast<std::uint32_t>(txStage.clear());''',
        'new': '''            ready_ = false;
            (void)txStage.clear();''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: frames dropped as the link went down are not told',
        'file': 'test/net/StationFlow.hpp',
        'old': '''if(std::exchange(lost_, lost) != lost) { frames_.dropped(); }''',
        'new': '''lost_ = lost;''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: a frame fault injection drops is waited for',
        'file': 'test/net/StationFlow.hpp',
        'old': '''if(eth_.health().injectedDrops == injected) { frames_.made(frame_); }''',
        'new': '''if(injected != ~std::uint32_t{0}) { frames_.made(frame_); }''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: the refusals of the link are not told',
        'file': 'test/net/StationFlow.hpp',
        'old': '''std::exchange(refused_, refused) != refused || !turn;''',
        'new': '''std::exchange(refused_, refused) == ~std::uint32_t{0} || !turn;''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: what is made is judged as if it were seen on the wire',
        'file': 'test/net/StationFlow.hpp',
        'old': '''          bounds.asMade      = true;
''',
        'new': '''          bounds.asMade      = false;
''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: FlowCheck is shown a frame as it leaves',
        'file': 'test/net/StationFlow.hpp',
        'old': '''        follow();
        say(frames_.left(bytes), bytes);
''',
        'new': '''        follow();
        say(flows.broken(bytes, true, now_()), bytes);
        say(frames_.left(bytes), bytes);
''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: an acknowledgement from the right edge of the window does not count',
        'file': 'test/net/StationFlow.hpp',
        'old': '''          bounds.takesAtEdge = true;
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: an acknowledgement in the place of an older one is not followed',
        'file': 'test/net/StationFlow.hpp',
        'old': '''        frames_.holds(eth_.txStage.size());
''',
        'new': '''''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
    {
        'name': 'StationFlow: what the ring lost is asked after the next frame is made',
        'file': 'test/net/StationFlow.hpp',
        'old': '''        follow();
        auto const bytes = packet.data();
''',
        'new': '''        auto const bytes = packet.data();
''',
        'target': 'test_fd_link',
        'command': ['{build}/net/test_fd_link'],
    },
]
