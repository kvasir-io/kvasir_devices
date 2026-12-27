#!/usr/bin/env python3
"""The never-compiled table: trait values an application's trait structs set that no test's trait set compiles.

    tools/net_trait_census.py --board FILE [--board FILE ...] [--tests DIR ...] [--library DIR]
                              [--compiled-elsewhere STRUCT=WHERE ...] [--title TEXT] [--command TEXT]
    tools/net_trait_census.py --self-test

A value of a trait (`tcp.rxBytes`, `features.lossProbe`, a driver's `timings.chunkBudget`) reaches code only in a
build whose trait set has it: an `if constexpr` on it, a buffer sized by it, a static_assert over the combination.
A value an application ships that no test compiles is code no test has seen - lossProbe was on in every board image
and off in most tests. This script reads the sources, builds nothing, and writes Markdown:

  * per application trait set (every struct in a --board file whose base chain reaches a library trait root -
    `BaseNetTraits`, a `Profile`, a driver's `DefaultTraits`): every value it sets itself, the library's default,
    how many of the tests' trait sets compile that value, and the values they do compile instead;
  * the never-compiled values of all of them together;
  * per application trait set the test trait set closest to it, and what that one still sets differently.

A test trait set is a struct of the same kind in a test source (default: test/net, test/net_fuzz, test/net_live):
its value of a trait is what it sets, else what its bases set, else the library's default - an aggregate it sets
(`tcp{.connections = 4}`) takes every member it does not name from the aggregate's own defaults. A template struct
counts once for every argument list a test source names it with. A value that is not a number, a bool or a duration
(an expression over a constant this script cannot read) is compared as its text, and marked.

Preprocessor branches are all read (a board header's `#ifdef` per board: each struct is one trait set). Exit
status: 0 the table was written, 2 a file could not be read. Options only; no environment variable is read.
"""
import argparse
import pathlib
import re
import sys
import tempfile
from collections import namedtuple

REPO = pathlib.Path(__file__).resolve().parent.parent
TEST_DIRS = ('test/net', 'test/net_fuzz', 'test/net_live')
LIBRARY_DIR = 'src/kvasir/Net'
# The structs a trait set derives from, in the library: (namespace suffix, name). A Profile is a BaseNetTraits.
ROOTS = {('Net', 'BaseNetTraits'): 'net', ('Tc6', 'DefaultTraits'): 'tc6 driver',
         ('Ch390', 'DefaultTraits'): 'ch390 driver', ('Linux', 'DefaultTraits'): 'fd link driver'}
DURATIONS = {'nanoseconds': 1, 'microseconds': 1000, 'milliseconds': 10**6, 'seconds': 10**9, 'minutes': 60 * 10**9,
             'hours': 3600 * 10**9, 'Seconds32': 10**9, 'Millis32': 10**6}
INTEGERS = {'size_t', 'uint8_t', 'uint16_t', 'uint32_t', 'uint64_t', 'int8_t', 'int16_t', 'int32_t', 'int64_t', 'int',
            'unsigned', 'long'}
LITERALS = {'ns': 1, 'us': 1000, 'ms': 10**6,
            's': 10**9, 'min': 60 * 10**9, 'h': 3600 * 10**9}


class Unknown(Exception):
    """A value this script cannot work out."""


class Duration(namedtuple('Duration', 'ns')):
    def __str__(self):
        for unit, size in (('h', LITERALS['h']), ('min', LITERALS['min']), ('s', LITERALS['s']), ('ms', LITERALS['ms']),
                           ('us', LITERALS['us'])):
            if self.ns and self.ns % size == 0:
                return f'{self.ns // size} {unit}'
        return f'{self.ns} ns'


class Text(str):
    """A value kept as its text: an expression over something this script cannot read."""


def show(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, Text):
        return f'`{value}` (text)'
    return str(value)


# ---- reading C++ (enough of it for trait structs) --------------------------------------------------------------

LEXEMES = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|(?<=\w)\'(?=\w)|\'(?:\\.|[^\'\\\n])*\'', re.S)


def strip(text):
    """Comments and preprocessor lines out, a string literal as "" and a character literal as 0 (no bracket in
    either is one), line breaks kept."""
    def replace(match):
        lexeme = match[0]
        if lexeme.startswith('//'):
            return ''
        if lexeme.startswith('/*'):
            return '\n' * lexeme.count('\n')
        if lexeme == "'":
            return ''   # a digit separator, 1'000
        return '""' if lexeme.startswith('"') else '0'
    text = LEXEMES.sub(replace, text)
    return '\n'.join('' if line.lstrip().startswith('#') else line for line in text.split('\n'))


def closing(text, start):
    """The index after the bracket matching the one at `start`."""
    pairs = {'{': '}', '(': ')', '[': ']'}
    depth = []
    for index in range(start, len(text)):
        letter = text[index]
        if letter in pairs:
            depth.append(pairs[letter])
        elif depth and letter == depth[-1]:
            depth.pop()
            if not depth:
                return index + 1
    raise Unknown('unbalanced brackets')


def split_top(text, separator):
    """`text` split at `separator` outside every bracket; a definition's closing brace ends its statement too."""
    parts, depth, begin = [], 0, 0
    index = 0
    while index < len(text):
        letter = text[index]
        if letter in '({[':
            depth += 1
        elif letter in ')}]':
            depth -= 1
            if depth == 0 and letter == '}' and separator == ';':
                after = index + 1
                while after < len(text) and text[after].isspace():
                    after += 1
                # a function body or a block: no `;` after it
                if text[after:after + 1] not in (';', ',', ')', ''):
                    parts.append(text[begin:index + 1])
                    begin = index + 1
        elif letter == separator and depth == 0:
            parts.append(text[begin:index])
            begin = index + 1
        index += 1
    parts.append(text[begin:])
    return [part.strip() for part in parts if part.strip()]


Struct = namedtuple('Struct', 'name namespace base params body file')
STRUCT = re.compile(r'(?:template\s*<(?P<params>[^{};]*?)>\s*)?\bstruct\s+(?P<name>\w+)\s*(?:final\s*)?'
                    r'(?::\s*(?:public\s+)?(?P<base>[^{;()]+?))?\s*\{')
NAMESPACE = re.compile(r'\bnamespace\s+(?P<name>\w+(?:::\w+)*)\s*\{')
MEMBER = re.compile(r'^(?:inline\s+)?static\s+(?:inline\s+)?constexpr\s+(?P<type>.*?)\s*\b(?P<name>\w+)\s*'
                    r'(?P<init>\{.*\}|=.*)$', re.S)
FIELD = re.compile(
    r'^(?P<type>[\w:<>, ]+?)\s+(?P<name>\w+)\s*(?P<init>\{.*\}|=.*)?$', re.S)


def structs_of(path):
    text = strip(path.read_text(errors='replace'))
    spaces = []
    for found in NAMESPACE.finditer(text):
        brace = found.end() - 1
        spaces.append((brace, closing(text, brace), found['name']))
    result = []
    for found in STRUCT.finditer(text):
        brace = found.end() - 1
        end = closing(text, brace)
        namespace = '::'.join(name for start, stop,
                              name in spaces if start < brace < stop)
        params = []
        for param in split_top(found['params'] or '', ','):
            words = re.findall(r'\w+', param.split('=')[0])
            if words:
                params.append(words[-1])
        result.append(Struct(found['name'], namespace, (found['base'] or '').strip(), params, text[brace + 1:end - 1],
                             path))
    return result, text


def constants_of(text):
    """Namespace-scope `constexpr` values of a file: {name: expression}."""
    found = {}
    for match in re.finditer(r'(?:inline\s+)?constexpr\s+[\w:<>]+\s+(\w+)\s*(?:=\s*([^;]+);|\{([^;{}]*)\};)', text):
        found.setdefault(match[1], (match[2] or match[3] or '').strip())
    return found


# ---- values ----------------------------------------------------------------------------------------------------

TOKEN = re.compile(r"\s*(?:(?P<number>0[xX][0-9a-fA-F]+|\d+(?:\.\d+)?)(?P<suffix>[a-zA-Z_]*)"
                   r"|(?P<name>(?:::)?\w+(?:::\w+)*)"
                   r"|(?P<op>[-+*/%(){}<>,.=?:]))")


class Expression:
    """A recursive-descent reading of + - * / %, brackets, numbers, bools, durations and names."""

    def __init__(self, text, lookup):
        self.tokens = []
        position = 0
        text = text.strip()
        while position < len(text):
            match = TOKEN.match(text, position)
            if not match or match.end() == position:
                raise Unknown(text)
            self.tokens.append(match)
            position = match.end()
        self.index = 0
        self.lookup = lookup
        self.text = text

    def peek(self, op=None):
        if self.index >= len(self.tokens):
            return None
        token = self.tokens[self.index]
        return token if op is None or token['op'] == op else None

    def take(self, op):
        if not self.peek(op):
            raise Unknown(self.text)
        self.index += 1

    def value(self):
        result = self.choice()
        if self.index != len(self.tokens):
            raise Unknown(self.text)
        return result

    def choice(self):
        """`a ? b : c` (a template's switch), else a sum."""
        condition = self.sum()
        if not self.peek('?'):
            return condition
        self.index += 1
        chosen = self.choice()
        self.take(':')
        other = self.choice()
        if not isinstance(condition, (bool, int)) or isinstance(condition, Text):
            raise Unknown(self.text)
        return chosen if condition else other

    def sum(self):
        left = self.product()
        while self.peek('+') or self.peek('-'):
            op = self.tokens[self.index]['op']
            self.index += 1
            right = self.product()
            left = combine(left, op, right)
        return left

    def product(self):
        left = self.unary()
        while self.peek('*') or self.peek('/') or self.peek('%'):
            op = self.tokens[self.index]['op']
            self.index += 1
            left = combine(left, op, self.unary())
        return left

    def unary(self):
        if self.peek('-'):
            self.index += 1
            return combine(0, '-', self.unary())
        if self.peek('('):
            self.index += 1
            inner = self.choice()
            self.take(')')
            return inner
        token = self.peek()
        if token is None:
            raise Unknown(self.text)
        self.index += 1
        if token['number'] is not None:
            number = float(token['number']) if '.' in token['number'] else int(
                token['number'], 0)
            suffix = token['suffix']
            if suffix in LITERALS:
                return Duration(int(number * LITERALS[suffix]))
            if suffix.lower().strip('uzl') == '':
                return number
            raise Unknown(self.text)
        name = token['name']
        if name is None:
            raise Unknown(self.text)
        if name in ('true', 'false'):
            return name == 'true'
        unit = name.split('::')[-1]
        if unit in INTEGERS and (self.peek('{') or self.peek('(')):
            close = '}' if self.peek('{') else ')'
            self.index += 1
            inner = self.sum()
            self.take(close)
            return inner
        if unit in DURATIONS and (self.peek('{') or self.peek('(')):
            close = '}' if self.peek('{') else ')'
            self.index += 1
            inner = self.sum()
            self.take(close)
            if isinstance(inner, Duration):
                return inner
            return Duration(int(inner * DURATIONS[unit]))
        if self.peek('(') or self.peek('{') or self.peek('<'):
            raise Unknown(self.text)   # a call or a template: not read
        return self.lookup(name)


def combine(left, op, right):
    if isinstance(left, Text) or isinstance(right, Text):
        raise Unknown(op)
    if isinstance(left, Duration) or isinstance(right, Duration):
        a = left.ns if isinstance(left, Duration) else left
        b = right.ns if isinstance(right, Duration) else right
        if op == '+':
            return Duration(a + b)
        if op == '-':
            return Duration(a - b)
        if op == '*':
            return Duration(a * b)
        if op == '/' and isinstance(right, Duration):
            return a // b
        if op == '/':
            return Duration(a // b)
        raise Unknown(op)
    if op == '+':
        return left + right
    if op == '-':
        return left - right
    if op == '*':
        return left * right
    if op == '/':
        if right == 0:
            raise Unknown('/ 0')
        return left // right if isinstance(left, int) and isinstance(right, int) else left / right
    if right == 0:
        raise Unknown('% 0')
    return left % right


class Census:
    """The structs of the library, the tests and the applications, and the trait sets among them."""

    def __init__(self, library_files, test_files, board_files):
        self.library, self.tests, self.boards = [], [], []
        self.constants = {}
        self.test_texts = []
        for bucket, files in ((self.library, library_files), (self.tests, test_files), (self.boards, board_files)):
            for path in files:
                found, text = structs_of(path)
                bucket.extend(found)
                for name, expression in constants_of(text).items():
                    self.constants.setdefault(name, expression)
                if bucket is self.tests:
                    self.test_texts.append(text)
        # Members the library reads only where a trait set has them (`requires { Resolved::ramBudget; }`)
        self.optional = set()
        for path in library_files:
            self.optional.update(re.findall(
                r'requires\s*\{\s*\w+::(\w+)\s*;', path.read_text(errors='replace')))
        self._statements, self._bases, self._effective, self._defaults = {}, {}, {}, {}
        # name: [library aggregates of that name] (two drivers may each have a `Timing`)
        self.aggregates = {}
        for struct in self.library:
            if not struct.base and 'static' not in struct.body:
                self.aggregates.setdefault(struct.name, []).append(struct)

    # -- finding structs
    def find(self, name, near, pool):
        """The struct `name` (perhaps qualified, perhaps with template arguments) seen from `near`."""
        bare = re.sub(r'<.*', '', name).strip()
        parts = bare.split('::')
        candidates = [struct for struct in pool if struct.name == parts[-1]
                      and (len(parts) == 1 or struct.namespace.endswith('::'.join(p for p in parts[:-1] if p))
                           or '::'.join(p for p in parts[:-1] if p) == 'Kvasir::Net::Profile'
                           and struct.namespace.endswith('Profile'))]
        if not candidates:
            return None
        same = [
            struct for struct in candidates if near is not None and struct.file == near.file]
        return (same or candidates)[0]

    def statements(self, struct):
        key = id(struct)
        if key not in self._statements:
            self._statements[key] = split_top(struct.body, ';')
        return self._statements[key]

    def base_of(self, struct):
        if id(struct) not in self._bases:
            self._bases[id(struct)] = self._base_of(struct)
        return self._bases[id(struct)]

    def _base_of(self, struct):
        if not struct.base:
            return None
        pools = (self.tests + self.boards +
                 self.library) if struct not in self.library else self.library
        return self.find(struct.base, struct, [s for s in pools if s is not struct])

    def root_of(self, struct, seen=()):
        if struct is None or struct in seen:
            return None
        for (namespace, name), kind in ROOTS.items():
            if struct.name == name and struct.namespace.split('::')[-1:] == [namespace]:
                return kind
        return self.root_of(self.base_of(struct), seen + (struct,))

    # -- values
    def lookup(self, struct, bindings, depth=0):
        def find(name):
            bare = name.split('::')[-1]
            if bare in bindings:
                return bindings[bare]
            chain = struct
            while chain is not None and depth < 8:
                for statement in self.statements(chain):
                    member = MEMBER.match(statement)
                    if member and member['name'] == bare:
                        return self.scalar(member['type'], member['init'], chain, bindings, depth + 1)
                chain = self.base_of(chain)
            if bare in self.constants and depth < 8:
                return Expression(self.constants[bare], self.lookup(None, {}, depth + 1)).value()
            raise Unknown(name)
        return find

    def scalar(self, kind, init, struct, bindings, depth=0):
        init = init.strip()
        if init.startswith('='):
            init = init[1:].strip()
        elif init.startswith('{') and init.endswith('}'):
            inner = init[1:-1].strip()
            unit = re.sub(r'<.*', '', kind).split('::')[-1]
            if unit in DURATIONS:
                init = f'{unit}{{{inner or 0}}}'
            else:
                init = inner or '0'
        try:
            value = Expression(init, self.lookup(
                struct, bindings, depth)).value()
        except (Unknown, RecursionError):
            return Text(' '.join(init.split()))
        unit = re.sub(r'<.*', '', kind).split('::')[-1]
        if unit in DURATIONS and not isinstance(value, Duration):
            value = Duration(int(value * DURATIONS[unit]))
        if unit == 'bool' and isinstance(value, int):
            value = bool(value)
        return value

    def namespace_of(self, struct):
        """Where an unqualified name in `struct` is looked up: its own namespace in the library, else its root's."""
        chain, seen = struct, []
        while chain is not None and chain not in seen and chain not in self.library:
            seen.append(chain)
            chain = self.base_of(chain)
        return (chain or struct).namespace

    def aggregate_of(self, kind, near):
        parts = re.sub(r'<.*', '', kind).strip().split('::')
        found = self.aggregates.get(parts[-1], [])
        qualifier = '::'.join(part for part in parts[:-1] if part)
        namespace = qualifier if qualifier else self.namespace_of(near)
        return next((aggregate for aggregate in found if aggregate.namespace.endswith(namespace)
                     or namespace.endswith(aggregate.namespace)), found[0] if len(found) == 1 else None)

    def defaults(self, aggregate):
        """{member: default} of a library aggregate."""
        if id(aggregate) in self._defaults:
            return self._defaults[id(aggregate)]
        values = self._defaults[id(aggregate)] = {}
        for statement in self.statements(aggregate):
            field = FIELD.match(statement)
            if not field or statement.startswith(('using', 'static', 'friend', 'constexpr', 'template')):
                continue
            init = field['init'] or '{}'
            values[field['name']] = self.scalar(
                field['type'], init, aggregate, {})
        return values

    def members(self, struct, bindings):
        """{member or member.field: value} that `struct` sets itself, and the aggregates it sets whole."""
        own, whole = {}, set()
        for statement in self.statements(struct):
            member = MEMBER.match(statement)
            if not member or '(' in member['type']:
                continue
            kind, name, init = member['type'], member['name'], member['init'].strip(
            )
            aggregate = self.aggregate_of(kind, struct)
            if aggregate is not None and init.startswith('{'):
                whole.add(name)
                for part in split_top(init[1:-1], ','):
                    designated = re.match(
                        r'^\.(\w+)\s*(=\s*(.*)|(\{.*\}))$', part, re.S)
                    if not designated:
                        own[f'{name}.?'] = Text(' '.join(part.split()))
                        continue
                    field_kind = next((field['type'] for field in map(FIELD.match, self.statements(aggregate))
                                       if field and field['name'] == designated[1]), '')
                    own[f'{name}.{designated[1]}'] = self.scalar(
                        field_kind, designated[2], struct, bindings)
            else:
                own[name] = self.scalar(kind, init, struct, bindings)
        return own, whole

    def effective(self, struct, bindings=None, seen=()):
        """{member or member.field: value} of the trait set `struct`: its own, else its bases', else the library's."""
        bindings = bindings or {}
        if struct is None or struct in seen:
            return {}
        key = (id(struct), tuple(sorted((name, repr(value))
               for name, value in bindings.items())))
        if key not in self._effective:
            self._effective[key] = self._effective_of(struct, bindings, seen)
        return dict(self._effective[key])

    def _effective_of(self, struct, bindings, seen):
        base = self.base_of(struct)
        base_bindings = {}
        if base is not None and base.params:
            arguments = re.search(r'<(.*)>', struct.base)
            values = split_top(arguments[1], ',') if arguments else []
            for param, text in zip(base.params, values):
                base_bindings[param] = self.scalar('', text, struct, bindings)
        values = self.effective(base, base_bindings, seen + (struct,))
        own, whole = self.members(struct, bindings)
        for name in whole:
            aggregate = None
            for statement in self.statements(struct):
                member = MEMBER.match(statement)
                if member and member['name'] == name:
                    aggregate = self.aggregate_of(member['type'], struct)
            for field, default in self.defaults(aggregate).items():
                values[f'{name}.{field}'] = default
        values.update(own)
        return values

    def instances(self, struct):
        """The argument lists a template struct is named with in the tests: [(label, bindings)]."""
        if not struct.params:
            return [(struct.name, {})]
        found = {}
        for text in self.test_texts:
            for match in re.finditer(rf'\b{struct.name}\s*<', text):
                start = match.end() - 1
                depth, index = 0, start
                while index < len(text):
                    depth += {'<': 1, '>': -1}.get(text[index], 0)
                    if depth == 0:
                        break
                    index += 1
                arguments = split_top(text[start + 1:index], ',')
                if len(arguments) != len(struct.params) or any(a in struct.params for a in arguments):
                    continue
                label = f"{struct.name}<{', '.join(arguments)}>"
                bindings = {p: self.scalar('', a, None, {})
                            for p, a in zip(struct.params, arguments)}
                found.setdefault(label, bindings)
        return list(found.items())

    def trait_sets(self, structs):
        """[(label, kind, the struct, its values, the values it sets itself)] of the trait sets among `structs`."""
        result = []
        for struct in structs:
            kind = self.root_of(struct)
            if kind is None:
                continue
            for label, bindings in self.instances(struct):
                own, _ = self.members(struct, bindings)
                result.append(
                    (label, kind, struct, self.effective(struct, bindings), own))
        return result

    def library_defaults(self, kind):
        for (namespace, name), root_kind in ROOTS.items():
            if root_kind == kind:
                root = self.find(f'{namespace}::{name}', None, self.library)
                if root is not None:
                    return self.effective(root)
        return {}


# ---- the table -------------------------------------------------------------------------------------------------

def table(census, title, command, elsewhere):
    tests = census.trait_sets(census.tests)
    boards = census.trait_sets(census.boards)
    lines = [f'# {title}', '', f'Generated by `{command}` - do not edit by hand; run it again.', '',
             f'{len(boards)} application trait set(s) against {len(tests)} test trait set(s) '
             f"({', '.join(sorted({kind for _, kind, *_ in tests}))}). A value counts as compiled when a test trait "
             "set of the same kind has it, set itself or inherited (the library's default included). `(text)`: an "
             'expression this script could not work out, compared as written.', '']
    never_all = {}
    nearest = []
    for label, kind, struct, values, own in boards:
        same = [(test_label, test_values) for test_label, test_kind,
                _, test_values, _ in tests if test_kind == kind]
        defaults = census.library_defaults(kind)
        # what the library reads: a member of its root (an aggregate's fields), or one it asks for if present; a
        # constant of the application's own (a frame size an expression uses) is no trait
        own = {name: value for name, value in own.items() if name in defaults or name in census.optional
               or name.endswith('.?')}
        rows = []
        for name in sorted(own):
            value = own[name]
            compiled = [test_label for test_label,
                        test_values in same if test_values.get(name) == value]
            others = sorted({show(test_values[name]) for _, test_values in same if name in test_values
                             and test_values[name] != value}, key=lambda text: (len(text), text))
            if any(name not in test_values for _, test_values in same):
                others.append('absent')
            rows.append((name, value, compiled, others, defaults.get(name)))
            if not compiled:
                never_all.setdefault((name, show(value)), []).append(label)
        never = [row for row in rows if not row[2]]
        lines += [f'## {label} ({kind}, {struct.file.name})', '']
        if label in elsewhere:
            lines += [f'Compiled whole elsewhere: {elsewhere[label]}.', '']
        lines += [f'{len(never)} of {len(rows)} value(s) it sets no test trait set compiles.', '',
                  '| trait | this value | library default | test sets with it | what the tests compile instead |',
                  '|---|---|---|---|---|']
        for name, value, compiled, others, default in rows:
            mark = '**none**' if not compiled else (f"{len(compiled)} ({', '.join(compiled[:3])}"
                                                    + (', ...' if len(compiled) > 3 else '') + ')')
            lines.append(f"| `{name}` | {show(value)} | {'-' if default is None else show(default)} | {mark} | "
                         f"{', '.join(others[:6]) + (', ...' if len(others) > 6 else '') or '-'} |")
        lines.append('')
        if same:
            scored = sorted(((sum(1 for name in own if test_values.get(name) == own[name]), test_label, test_values)
                             for test_label, test_values in same), key=lambda item: (-item[0], item[1]))
            hits, test_label, test_values = scored[0]
            nearest.append((label, test_label, hits, len(own),
                            [name for name in sorted(own) if test_values.get(name) != own[name]]))
    lines += ['## Never compiled, all application trait sets', '']
    if never_all:
        lines += ['| trait | value | set by |', '|---|---|---|']
        lines += [f"| `{name}` | {value} | {', '.join(labels)} |" for (
            name, value), labels in sorted(never_all.items())]
    else:
        lines.append('Every value is compiled by some test trait set.')
    lines += ['', '## The closest test trait set', '', '| application | closest test set | values alike | differs in |',
              '|---|---|---|---|']
    lines += [f"| {label} | {test_label} | {hits} of {total} | {', '.join(f'`{name}`' for name in differ) or '-'} |"
              for label, test_label, hits, total, differ in nearest]
    return '\n'.join(lines) + '\n', sum(len(labels) for labels in never_all.values())


def sources(directories):
    files = []
    for directory in directories:
        files += sorted(path for path in pathlib.Path(directory).rglob('*')
                        if path.suffix in ('.hpp', '.cpp', '.h') and path.is_file())
    return files


# ---- the self-test: a library, tests and an application made here ----------------------------------------------

LIBRARY = """
template<typename T> constexpr void check() {
    if constexpr(requires { T::ramBudget; }) {}
}
namespace Kvasir::Net {
struct TcpSizing {
    std::size_t connections = 8;
    std::size_t rxBytes = 4096;
};
struct TcpFeatures {
    bool sack = true;
    bool lossProbe = false;
};
struct BaseNetTraits {
    static constexpr TcpSizing tcp{};
    static constexpr TcpFeatures features{};
    static constexpr std::chrono::milliseconds tcpRtoMin{200};
    static constexpr bool adminServer = false;
};
namespace Profile {
    struct Streaming : BaseNetTraits {
        static constexpr TcpSizing tcp{.rxBytes = 16384};
    };
}
}
namespace Kvasir::Chip {
inline constexpr std::size_t ringBytes = 16384;
}
namespace Kvasir::Other {
struct Timing { std::chrono::milliseconds poll{1}; };   // a second aggregate of the name: not the driver's
}
namespace Kvasir::Tc6 {
struct Timing { std::chrono::milliseconds chunkBudget{2}; };
struct DefaultTraits {
    static constexpr Timing timings{};
    static constexpr bool adminServer = false;
};
}
"""
TESTS = """
struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr TcpSizing tcp{.connections = 20};   // rxBytes falls back to the aggregate's 4096
};
struct LossSizing : Sizing {
    static constexpr TcpFeatures features{.lossProbe = true};
    static constexpr std::chrono::milliseconds tcpRtoMin{std::chrono::seconds{1} / 5};
};
template<std::size_t Rx, bool Many>
struct WindowSizing : Kvasir::Net::BaseNetTraits {
    static constexpr TcpSizing tcp{.connections = Many ? 20 : 8, .rxBytes = Rx};
};
using A = WindowSizing<8192, false>;
using B = WindowSizing<2 * 1024, true>;
struct Streams : Kvasir::Net::Profile::Streaming {};
struct NotTraits { static constexpr int x = 1; };
struct DriverSizing : Kvasir::Tc6::DefaultTraits {
    static constexpr bool adminServer = true;   // a driver's: compiles nothing of the stack's adminServer
};
"""
BOARD = """
#ifdef ONE
struct BoardTraits : Kvasir::Net::BaseNetTraits {
    static constexpr std::size_t frame = 1024;
    static constexpr Kvasir::Net::TcpSizing tcp{
      .connections = 20,
      .rxBytes = Kvasir::Chip::ringBytes / frame * 512};   // 8192: a template instance compiles it
    static constexpr Kvasir::Net::TcpFeatures features{.sack = false, .lossProbe = true};
    static constexpr bool adminServer = true;   // no test sets it
    static constexpr std::size_t ramBudget = 64 * 1024;   // read if present: a trait, no test has it
    static constexpr std::chrono::milliseconds tcpRtoMin{200ms};
};
struct BoardDriver : Kvasir::Tc6::DefaultTraits {
    static constexpr Kvasir::Tc6::Timing timings{.chunkBudget{std::chrono::milliseconds{6}}};
};
#endif
"""


def self_test():
    failures = []

    def expect(what, got, wanted):
        ok = got == wanted
        print(f"  {what:76} {'ok' if ok else 'FAILED'}" +
              ('' if ok else f'  got {got!r}, expected {wanted!r}'))
        if not ok:
            failures.append(what)

    with tempfile.TemporaryDirectory(prefix='net_trait_census_') as directory:
        root = pathlib.Path(directory)
        for name, text in (('lib/NetTraits.hpp', LIBRARY), ('test/sizing.cpp', TESTS), ('board/Config.hpp', BOARD)):
            (root / name).parent.mkdir(parents=True, exist_ok=True)
            (root / name).write_text(text)
        census = Census([root / 'lib/NetTraits.hpp'], [root /
                        'test/sizing.cpp'], [root / 'board/Config.hpp'])
        tests = {label: values for label, _, _, values,
                 _ in census.trait_sets(census.tests)}
        expect('the test trait sets: struct, derived, template instances, a profile, a driver', sorted(tests),
               ['DriverSizing', 'LossSizing', 'Sizing', 'Streams', 'WindowSizing<2 * 1024, true>',
                'WindowSizing<8192, false>'])
        expect("an aggregate set takes the members it does not name from its own defaults",
               tests['Sizing'].get('tcp.rxBytes'), 4096)
        expect('a derived set inherits what its base sets',
               tests['LossSizing'].get('tcp.connections'), 20)
        expect('a profile is a base like any other',
               tests['Streams'].get('tcp.rxBytes'), 16384)
        expect('a template argument is the value',
               tests['WindowSizing<2 * 1024, true>'].get('tcp.rxBytes'), 2048)
        expect("a template's switch (a ? b : c) is worked out", [tests[name].get('tcp.connections') for name in (
            'WindowSizing<2 * 1024, true>', 'WindowSizing<8192, false>')], [20, 8])
        expect('a duration of another unit is the same duration', tests['LossSizing'].get('tcpRtoMin'),
               Duration(200 * 10**6))
        boards = census.trait_sets(census.boards)
        expect('the application trait sets (a struct without a trait base is none)', [b[0] for b in boards],
               ['BoardTraits', 'BoardDriver'])
        expect("a driver's aggregate is its own namespace's, its default that one's", (boards[1][4], tests[
            'DriverSizing'].get('timings.chunkBudget')), ({'timings.chunkBudget': Duration(6 * 10**6)},
                                                          Duration(2 * 10**6)))
        own = boards[0][4]
        expect('its values: an expression over a library constant and its own', own.get(
            'tcp.rxBytes'), 8192)
        expect('a chrono literal', own.get('tcpRtoMin'), Duration(200 * 10**6))
        text, never = table(census, 'T', 'cmd', {})
        expect("never compiled: sack off, the admin server (a driver's does not count), the budget, the driver's "
               "timing; not the application's own constant", sorted(
                   line.split('|')[1].strip() for line in text.split('## Never compiled')[1].splitlines()
                   if line.startswith('| `')),
               ['`adminServer`', '`features.sack`', '`ramBudget`', '`timings.chunkBudget`'])
        expect('their count', never, 4)
        expect('a value only a template instance compiles is compiled', '| `tcp.rxBytes` | 8192 | 4096 | 1 '
               '(WindowSizing<8192, false>)' in text, True)
        expect('the closest test set is the one with the most values alike',
               '| BoardTraits | LossSizing | 3 of 7 |' in text, True)
    print('self-test: ' +
          ('all checks passed' if not failures else f'{len(failures)} FAILED'))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--board', action='append', default=[], type=pathlib.Path,
                        help="an application's header with trait structs (each such struct is one trait set)")
    parser.add_argument('--tests', nargs='+', type=pathlib.Path,
                        help=f"test sources (default: {', '.join(TEST_DIRS)})")
    parser.add_argument('--library', type=pathlib.Path, default=REPO / LIBRARY_DIR,
                        help=f'the library sources (default {LIBRARY_DIR})')
    parser.add_argument('--compiled-elsewhere', action='append', default=[], metavar='STRUCT=WHERE',
                        help='a trait set some other build compiles whole (said under its heading)')
    parser.add_argument(
        '--title', default='Never compiled: trait values no test compiles')
    parser.add_argument(
        '--command', help='the command line written into the table (default: this one)')
    parser.add_argument('--output', type=pathlib.Path,
                        help='write the table here (default: print it)')
    parser.add_argument('--self-test', action='store_true',
                        help='a census of sources made here')
    options = parser.parse_args()
    if options.self_test:
        return self_test()
    if not options.board:
        parser.error('at least one --board is needed')
    try:
        census = Census(sources([options.library]), sources(options.tests or [REPO / d for d in TEST_DIRS]),
                        options.board)
        elsewhere = dict(item.split('=', 1)
                         for item in options.compiled_elsewhere)
        command = options.command or ' '.join(
            ['tools/net_trait_census.py', *sys.argv[1:]])
        text, never = table(census, options.title, command, elsewhere)
    except (OSError, Unknown) as error:
        print(f'net_trait_census: {error}', file=sys.stderr)
        return 2
    if options.output:
        options.output.write_text(text)
        print(f'{never} never-compiled value(s) written to {options.output}')
    else:
        sys.stdout.write(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
