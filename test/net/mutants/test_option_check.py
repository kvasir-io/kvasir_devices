"""Mutants the test `test_option_check` has to notice (tools/net_mutate.py): the check itself, broken."""

MUTANTS = [
    {
        'name': 'a missing timestamp on an agreed connection is let through',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(agreed && !segment->rst && !segment->timestamps) {''',
        'new': '''if(agreed && !segment->rst && !segment->timestamps && segment->syn) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a reset has to carry the timestamp too',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(agreed && !segment->rst && !segment->timestamps) {''',
        'new': '''if(agreed && !segment->timestamps) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'agreed when either end offered',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''bool const agreed = connection.ours.timestamps && connection.theirs.timestamps;''',
        'new': '''bool const agreed = connection.ours.timestamps || connection.theirs.timestamps;''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a timestamp without agreement is let through',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(!agreed && segment->timestamps) {''',
        'new': '''if(!agreed && segment->timestamps && segment->rst) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'our own permission counts for the blocks we send',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(segment->sackBlocks && !connection.theirs.sackPermitted) {''',
        'new': '''if(segment->sackBlocks && !connection.ours.sackPermitted) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'what the peer sends is judged as well',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        connection.synchronized = true;
        if(!sent) {''',
        'new': '''        connection.synchronized = true;
        if(false) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a damaged frame is believed',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(WireCheck::broken(frame, from)) { return std::nullopt; }''',
        'new': '''if(WireCheck::broken(frame, from) && frame.empty()) { return std::nullopt; }''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the SYN-ACK may carry a timestamp the SYN did not offer',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(answer && segment->timestamps && !connection.theirs.timestamps) {''',
        'new': '''if(answer && segment->timestamps && !connection.theirs.seen) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'crossing SYNs are judged like an answer',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''&& connection.theirs.seen && !connection.ours.seen;''',
        'new': '''&& connection.theirs.seen;''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a new handshake on the same sockets keeps the old agreement',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(!segment->ack && connection.synchronized) { connection = Connection{}; }''',
        'new': '''if(!segment->ack && !connection.synchronized) { connection = Connection{}; }''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the peer\'s port is not part of the connection',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        segment.key[34]             = bytes.u8(theirPort);
        segment.key[35]             = bytes.u8(theirPort + 1);''',
        'new': '''        segment.key[34]             = bytes.u8(theirPort) & 0U;
        segment.key[35]             = bytes.u8(theirPort + 1) & 0U;''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a connection without a handshake is kept',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''connections_.erase(segment->key);''',
        'new': '''(void)segment;''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'it never forgets',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(connections_.size() > mostConnections) { connections_.clear(); }''',
        'new': '''if(connections_.size() > mostConnections) { (void)segment; }''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'an acknowledgement at the first reported octet is no reneging',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(!before(ack, range.left)) { reneged = true; }''',
        'new': '''if(before(range.left, ack)) { reneged = true; }''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence: any data given after a hold, not that octet',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''if(connection.holding && within(connection.acknowledged, data)) {''',
        'new': '''if(connection.holding) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence: every acknowledgement inside given data holds back',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''[&](Range const& data) { return within(ack, data); })''',
        'new': '''[&](Range const& data) { return within(ack, data) || true; })''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence: any acknowledgement inside given data holds back, one short of reported data or not',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''[&](Range const& range) { return range.left == ack + 1; });''',
        'new': '''[&](Range const& range) { return range.left == ack + 1 || true; });''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence reaches every range reported, not only those the octet sent again reaches',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''            if(before(end, range.left)) { continue; }''',
        'new': '''            if(before(end, range.left) && false) { continue; }''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence never ends',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''          = connection.mayStopInsideUntil && before(ack, *connection.mayStopInsideUntil);''',
        'new': '''          = connection.mayStopInsideUntil.has_value();''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the hold-back licence: a hold alone, without that octet sent again',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        connection.acknowledged = ack;
''',
        'new': '''        connection.acknowledged = ack;
        if(connection.holding) { connection.mayStopInsideUntil = toldReachedBy(connection, ack + 1); }
''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    # RFC 7323 section 5.4: our TSval never goes back (testOurTimestampNeverGoesBack).
    {
        'name': 'an earlier TSval of ours is let through',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal && before(segment->tsVal, *connection.ourTsVal)) {''',
        'new': '''        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal && before(*connection.ourTsVal, segment->tsVal)) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'a reset has to keep the clock too',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal''',
        'new': '''        if(segment->timestamps) {
            if(connection.ourTsVal''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'our SYN is not judged for its timestamp',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''            if(sent && segment->timestamps) {
                if(connection.ourTsVal && before(segment->tsVal, *connection.ourTsVal)) {''',
        'new': '''            if(sent && segment->timestamps) {
                if(false) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
    {
        'name': 'the clock is compared as a plain number (no wrap)',
        'file': 'test/net/OptionCheck.hpp',
        'old': '''        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal && before(segment->tsVal, *connection.ourTsVal)) {''',
        'new': '''        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal && segment->tsVal < *connection.ourTsVal) {''',
        'target': 'test_option_check',
        'command': ['{build}/net/test_option_check'],
    },
]
