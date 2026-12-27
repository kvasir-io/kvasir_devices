"""Mutants the cell of the radio's networks has to notice (tools/net_mutate.py): the layout both sides share, and the
tool that writes it."""

_CELL = 'src/kvasir/Net/drivers/Cyw43/Cyw43StoredNetworks.hpp'
_TOOL = 'tools/cyw43_networks.py'
_TEST = ['{build}/net/test_cyw43_stored_networks']
_SELF_TEST = ['python3', '-B',
              '{repo}/tools/cyw43_networks.py', '--self-test', '--reader', *_TEST]


def _mutant(name, file, old, new, command):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_cyw43_stored_networks',
            'command': command}


MUTANTS = [
    _mutant('the access point comes before the station', _CELL,
            '''    StoredNetwork station;       // the network the radio joins
    StoredNetwork accessPoint;   // the network it serves''',
            '''    StoredNetwork accessPoint;   // the network it serves
    StoredNetwork station;       // the network the radio joins''', _TEST),
    _mutant('the lengths change places', _CELL,
            '''    std::uint8_t         ssidLength{0};
    std::uint8_t         passphraseLength{0};''',
            '''    std::uint8_t         passphraseLength{0};
    std::uint8_t         ssidLength{0};''', _TEST),
    _mutant('a shorter network leaves the longer one behind it', _CELL,
            '''        *this = StoredNetwork{};
''', '', _TEST),
    _mutant('an SSID length past the array is followed', _CELL,
            '''return {ssid.data(), std::min<std::size_t>(ssidLength, ssid.size())};''',
            '''return {ssid.data(), ssidLength};''', _TEST),
    _mutant('a passphrase length past the array is followed', _CELL,
            '''return {passphrase.data(), std::min<std::size_t>(passphraseLength, passphrase.size())};''',
            '''return {passphrase.data(), passphraseLength};''', _TEST),
    _mutant('the cell is somewhere else', _CELL, '''flashOffset  = 0x1F'B000U;''',
            '''flashOffset  = 0x1F'C000U;''', _TEST),
    _mutant('the tool writes the cell somewhere else', _TOOL, '''FLASH_OFFSET = 0x1FB000''',
            '''FLASH_OFFSET = 0x1FC000''', _SELF_TEST),
    _mutant('the tool writes the roles the other way round', _TOOL,
            '''ROLES = ("station", "access point")''', '''ROLES = ("access point", "station")''', _SELF_TEST),
    _mutant('the CRC leaves the header out', _TOOL, '''zlib.crc32(head + data)) + data''',
            '''zlib.crc32(data)) + data''', _SELF_TEST),
    _mutant('a refused line is quoted', _TOOL,
            '''raise CredentialsError(f"{path}: line {number} is not KEY=value")''',
            '''raise CredentialsError(f"{path}: line {number} is not KEY=value: {line}")''', _SELF_TEST),
    _mutant('a file the group can read is taken', _TOOL, '''if st.st_mode & 0o077:''',
            '''if st.st_mode & 0o007:''', _SELF_TEST),
    _mutant('an open access point is taken', _TOOL,
            '''    if role == "access point" and not passphrase:''', '''    if False:''', _SELF_TEST),
    _mutant('of two networks for one role the last counts', _TOOL,
            '''        if field in found[role]:''', '''        if False:''', _SELF_TEST),
]
