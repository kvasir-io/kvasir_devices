"""Mutants the test `test_log_gate` has to notice (tools/net_mutate.py): the host tests' verdict on warnings made
blind, or made to fail what a test expected."""

_SHIM = 'test/net/shims/uc_log/uc_log.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _SHIM,
        'old': old,
        'new': new,
        'target': 'test_log_gate',
        'command': ['{build}/net/test_log_gate'],
    }


MUTANTS = [
    _mutant('a warning no test expected is said but does not fail the program',
            '''            std::_Exit(1);''',
            '''            std::fflush(stderr);'''),
    _mutant('a warning is no verdict again',
            '''#define UC_LOG_W(...) ::UcLogShim::gate.log("warning", #__VA_ARGS__, __FILE__, __LINE__)''',
            '''#define UC_LOG_W(...) ((void)#__VA_ARGS__)'''),
    _mutant('an error is no verdict',
            '''#define UC_LOG_E(...) ::UcLogShim::gate.log("error", #__VA_ARGS__, __FILE__, __LINE__)''',
            '''#define UC_LOG_E(...) ((void)#__VA_ARGS__)'''),
    _mutant('a test build is not judged',
            '''    static constexpr bool judged = true;''',
            '''    static constexpr bool judged = false;'''),
    _mutant('an allowed line still fails',
            '''        if(allowed(formatOf(text))) {''',
            '''        if(false) {'''),
    _mutant('a prefix is matched against the text as written, its quote first',
            '''        if(allowed(formatOf(text))) {''',
            '''        if(allowed(text)) {'''),
    _mutant('a line taken stays unexpected',
            '''            site.expected += site.unexpected;
            site.unexpected = 0;''',
            '''            site.expected += site.unexpected;'''),
    _mutant('taken counts what it counted before again',
            '''            site.counted = site.expected;''',
            ''''''),
    _mutant('taken expects every line logged later too',
            '''    [[nodiscard]] std::size_t taken(std::string_view prefix) {
        std::size_t count = 0;''',
            '''    [[nodiscard]] std::size_t taken(std::string_view prefix) {
        allowed_.emplace_back(prefix);
        std::size_t count = 0;'''),
]
