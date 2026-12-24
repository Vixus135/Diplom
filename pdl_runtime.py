"""Local, deliberately limited PDL-2 interpreter; no hardware transport or eval."""
from dataclasses import dataclass
from pathlib import Path
import math
import operator
import re
import tempfile
from motion_profile import nominal_duration, blend_fraction, START_LAG_S


class PdlError(ValueError):
    pass


TOKEN = re.compile(r"\s+|--[^\n]*|'(?:''|[^'\n])*'|(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?|\$?[A-Za-z_][A-Za-z_0-9]*|:=|<>|<=|>=|::|[+*/=<>(),.{}\[\]:-]")
NAME = re.compile(r"[A-Z_][A-Z_0-9]*\Z")
OPS = {"OR": 1, "AND": 2, "=": 3, "<>": 3, "<": 3, ">": 3, "<=": 3, ">=": 3,
       "+": 4, "-": 4, "*": 5, "/": 5, "MOD": 5}
BIN = {"=": operator.eq, "<>": operator.ne, "<": operator.lt, ">": operator.gt,
       "<=": operator.le, ">=": operator.ge, "+": operator.add, "-": operator.sub,
       "*": operator.mul, "/": operator.truediv, "MOD": operator.mod}
TYPES = {"INTEGER", "REAL", "BOOLEAN", "JOINTPOS", "POSITION", "STRING"}
# Only the explicit diagnostic subset of the controller parameter arrays.
# These are supported index ranges for Simulation, NOT controller dimensions.
ARM_UNKNOWN = {"RB_MODEL", "RB_FAMILY", "RB_VARIANT", "RB_STATE",
               "ARM_SPD_OVR", "ARM_ACC_OVR", "ARM_DEC_OVR"}
SIM_CONFIG = {"$NUM_JNT_AXES": 4, "$NUM_AUX_AXES": 0}
STATIC_SCALARS = {"$RBT_CNFG", "$IPERIOD", "$DYN_GAIN", "$TOOL_MASS"}
STATIC_ARRAYS = {
    "$TX_RATE": (4,), "$MTR_SPD_LIM": (4,), "$JERK": (4,),
    "$DYN_MODEL": (10,), "$DYN_FILTER2": (1, 5),
}
BUILTINS = ({"TRUE", "FALSE", "NL", "$CNFG_CARE", "$PROG_SPD_OVR", "$CRNT_DATA", "$TIMER"}
            | {"$ARM_DATA"} | set(SIM_CONFIG) | STATIC_SCALARS | set(STATIC_ARRAYS))


@dataclass(frozen=True)
class Unavailable:
    parameter: str

    def __bool__(self):
        raise PdlError(f"{self.parameter}: N/A нельзя использовать в условии")


@dataclass(frozen=True)
class SystemArray:
    name: str
    dimensions: tuple

    def __bool__(self):
        raise PdlError(f"{self.name}: укажите индекс массива")


class Line:
    def __init__(self, number, source):
        self.number, self.tokens, self.i = number, [], 0
        pos = 0
        while pos < len(source):
            m = TOKEN.match(source, pos)
            if not m:
                self.fail(f"неизвестный символ {source[pos]!r}")
            t = m[0]
            pos = m.end()
            if t.startswith("--"):
                break
            if not t.isspace():
                self.tokens.append(t if t.startswith("'") else t.upper())

    def fail(self, message):
        raise SyntaxError(f"{self.number}: {message}")

    def peek(self):
        return self.tokens[self.i] if self.i < len(self.tokens) else ""

    def pop(self):
        t = self.peek()
        if not t:
            self.fail("неожиданный конец строки")
        self.i += 1
        return t

    def take(self, t):
        if self.peek() == t:
            self.i += 1
            return True
        return False

    def need(self, t):
        if not self.take(t):
            self.fail(f"ожидается {t}, получено {self.peek() or 'конец строки'}")

    def name(self):
        t = self.pop()
        if not NAME.fullmatch(t):
            self.fail(f"ожидается имя, получено {t}")
        return t

    def end(self):
        if self.peek():
            self.fail(f"лишний текст: {self.peek()}")

    def args(self, end):
        items = []
        if not self.take(end):
            items.append(self.expr())
            while self.take(","):
                items.append(self.expr())
            self.need(end)
        return tuple(items)

    def expr(self, precedence=0):
        t = self.pop()
        if t in ("+", "-", "NOT"):
            node = ("unary", t, self.expr(6))
        elif t == "(":
            node = self.expr()
            self.need(")")
        elif t == "{":
            node = ("vector", self.args("}"))
        elif t.startswith("'"):
            node = ("lit", t[1:-1].replace("''", "'"))
        elif re.fullmatch(r"(?:\d+(?:\.\d*)?|\.\d+)(?:E[+-]?\d+)?", t):
            node = ("lit", float(t) if "." in t or "E" in t else int(t))
        elif NAME.fullmatch(t) or t.startswith("$"):
            node = ("call", t, self.args(")")) if self.take("(") else ("var", t)
        else:
            self.fail(f"ожидается выражение, получено {t}")
        while True:
            if self.take("["):
                indices = self.args("]")
                if not indices:
                    self.fail("требуется индекс массива")
                node = ("index", node, indices)
            elif self.take("."):
                node = ("field", node, self.name())
            else:
                break
        while self.peek() in OPS and OPS[self.peek()] >= precedence:
            op = self.pop()
            node = ("bin", op, node, self.expr(OPS[op] + 1))
        return node


@dataclass
class Program:
    name: str
    constants: list
    variables: dict
    code: list


def parse_program(source):
    if len(source) > 250_000:
        raise SyntaxError("Программа слишком большая")
    # Tokenize physical lines first so strings and comments cannot affect nesting.
    lines = []
    pending = None
    closing = []
    pairs = {"(": ")", "[": "]", "{": "}"}
    for n, raw in enumerate(source.lstrip("\ufeff").splitlines(), 1):
        part = Line(n, raw)
        if not part.tokens:
            continue
        if pending is None:
            pending = part
        else:
            pending.tokens.extend(part.tokens)
        for token in part.tokens:
            if token in pairs:
                closing.append(pairs[token])
            elif token in (")", "]", "}"):
                if not closing or closing.pop() != token:
                    part.fail(f"неожиданная скобка {token}")
        if not closing:
            lines.append(pending)
            pending = None
    if pending is not None:
        pending.fail(f"ожидается {closing[-1]}")
    if not lines:
        raise SyntaxError("Нет программы")
    header = lines.pop(0)
    header.need("PROGRAM")
    name = header.name()
    if header.take("PROG_ARM"):
        header.need("=")
        header.need("1")
    header.end()
    constants, variables, code = [], {}, []
    declared = set(BUILTINS)
    phase, stack, labels, jumps = "", [], {}, []
    def emit(line, op, *args):
        code.append([line.number, op, *args])
        return len(code)-1
    def declare(l, v):
        if v in declared:
            l.fail(f"повторное объявление {v}")
        declared.add(v)
    for l in lines:
        head = l.peek()
        if phase != "BODY":
            if head in ("CONST", "VAR", "BEGIN"):
                phase = l.pop()
                l.end()
                if phase == "BEGIN":
                    phase = "BODY"
                continue
            if phase == "CONST":
                v = l.name()
                declare(l, v)
                l.need("=")
                constants.append((l.number, v, l.expr()))
            elif phase == "VAR":
                names = [l.name()]
                while l.take(","):
                    names.append(l.name())
                l.need(":")
                kind = l.pop()
                if kind not in TYPES:
                    l.fail(f"тип {kind} не поддерживается")
                for v in names:
                    declare(l, v)
                    variables[v] = kind
            else:
                l.fail("ожидается CONST, VAR или BEGIN")
            l.end()
            continue
        if head == "END":
            l.pop()
            l.need(name)
            l.end()
            if stack:
                l.fail("незакрытый IF/FOR/WHILE")
            if l is not lines[-1]:
                l.fail("инструкции после END")
            phase = "DONE"
            break
        if head == "IF":
            l.pop()
            cond = l.expr()
            l.need("THEN")
            stack.append(("IF", emit(l, "JF", cond, None)))
        elif head == "ELSE":
            l.pop()
            if not stack or stack[-1][0] != "IF":
                l.fail("ELSE без IF")
            _, idx = stack.pop()
            j = emit(l, "JUMP", None)
            code[idx][-1] = len(code)
            stack.append(("ELSE", j))
        elif head == "ENDIF":
            l.pop()
            if not stack or stack[-1][0] not in ("IF", "ELSE"):
                l.fail("ENDIF без IF")
            _, idx = stack.pop()
            code[idx][-1] = len(code)
        elif head == "WHILE":
            l.pop()
            cond = l.expr()
            l.need("DO")
            stack.append(("WHILE", emit(l, "JF", cond, None)))
        elif head == "ENDWHILE":
            l.pop()
            if not stack or stack[-1][0] != "WHILE":
                l.fail("ENDWHILE без WHILE")
            _, idx = stack.pop()
            emit(l, "BACK", idx)
            code[idx][-1] = len(code)
        elif head == "FOR":
            l.pop()
            v = l.name()
            if variables.get(v) != "INTEGER":
                l.fail("счётчик FOR должен быть INTEGER")
            l.need(":=")
            start = l.expr()
            l.need("TO")
            end = l.expr()
            l.need("DO")
            stack.append(("FOR", emit(l, "FOR", v, start, end, None)))
        elif head == "ENDFOR":
            l.pop()
            if not stack or stack[-1][0] != "FOR":
                l.fail("ENDFOR без FOR")
            _, idx = stack.pop()
            emit(l, "NEXT", idx)
            code[idx][-1] = len(code)
        elif head == "GOTO":
            l.pop()
            label = l.name()
            jumps.append((emit(l, "GOTO", None), label, tuple(stack)))
        elif len(l.tokens) == 2 and l.tokens[1] == "::":
            label = l.name()
            l.need("::")
            if label in labels:
                l.fail("повторная метка")
            labels[label] = (len(code), tuple(stack))
        elif head == "MOVE":
            l.pop()
            linear = l.take("LINEAR")
            if not linear:
                l.take("JOINT")
            l.need("TO")
            goal = l.expr()
            emit(l, "MOVE", goal, linear, l.take("ADVANCE"))
        elif head == "DELAY":
            l.pop()
            emit(l, "DELAY", l.expr())
        elif head == "OPEN":
            l.pop()
            l.need("FILE")
            file = l.name()
            if variables.get(file) != "INTEGER":
                l.fail("дескриптор файла должен быть INTEGER")
            l.need("(")
            path = l.expr()
            l.need(",")
            mode = l.expr()
            l.need(")")
            emit(l, "OPEN", file, path, mode)
        elif head == "WRITE":
            l.pop()
            file = None if l.peek() == "(" else l.name()
            if file and variables.get(file) != "INTEGER":
                l.fail("дескриптор WRITE должен быть INTEGER")
            l.need("(")
            emit(l, "WRITE", file, l.args(")"))
        elif head == "CLOSE":
            l.pop()
            l.need("FILE")
            file = l.name()
            if variables.get(file) != "INTEGER":
                l.fail("дескриптор CLOSE должен быть INTEGER")
            emit(l, "CLOSE", file)
        else:
            target = l.expr()
            if target[0] not in ("var", "index"):
                l.fail("неподдерживаемая инструкция")
            l.need(":=")
            emit(l, "SET", target, l.expr())
        l.end()
        if len(stack) > 64:
            l.fail("слишком глубокая вложенность")
    if phase != "DONE":
        raise SyntaxError(f"Ожидается BEGIN и END {name}")
    for idx, label, scope in jumps:
        if label not in labels:
            raise SyntaxError(f"{code[idx][0]}: неизвестная метка {label}")
        target, target_scope = labels[label]
        if scope[:len(target_scope)] != target_scope:
            raise SyntaxError(f"{code[idx][0]}: GOTO внутрь другого блока не поддерживается")
        code[idx][-1] = target
    return Program(name, constants, variables, code)


@dataclass(frozen=True)
class Snapshot:
    joints: tuple
    currents: tuple
    time_s: float | None = None  # successful local physics clock, excluding HOLD


@dataclass(frozen=True)
class Position:
    xyz: tuple


@dataclass(frozen=True)
class Move:
    goal: object
    speed: float
    linear: bool
    advance: bool
    line: int


def finite_number(x):
    if isinstance(x, Unavailable):
        raise PdlError(f"{x.parameter}: N/A нельзя использовать в вычислениях")
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise PdlError("ожидается конечное число")
    return x


def integer(x):
    x = finite_number(x)
    if int(x) != x or abs(x) > 2147483647:
        raise PdlError("ожидается INTEGER")
    return int(x)


def index_of(x, length):
    i = integer(x)
    if not 1 <= i <= length:
        raise PdlError(f"индекс {i} вне 1…{length}")
    return i-1


class RunLogs:
    """Every run owns an isolated directory; PDL paths only supply file names."""
    def __init__(self, root, console):
        root = Path(root)
        root.mkdir(parents=True, exist_ok=True)
        self.directory = Path(tempfile.mkdtemp(prefix="pdl-", dir=root))
        self.console, self.handles, self.size = console, {}, 0
        self.file_stats = {}
        self.write_observer = None
        self.telemetry = None
        self.unavailable_parameters = set()

    def note_unavailable(self, parameter):
        if not self.unavailable_parameters:
            self.console("PDL: параметры реального контроллера без модели/подтверждённых значений будут записаны как N/A; числовое использование запрещено.\n")
        self.unavailable_parameters.add(parameter)
        if self.telemetry is not None:
            self.telemetry.meta["unavailable_controller_parameters"] = sorted(self.unavailable_parameters)

    def open(self, handle, path, mode):
        if not isinstance(path, str) or not isinstance(mode, str):
            raise PdlError("OPEN FILE: ожидаются строки пути и режима")
        if handle in self.handles:
            raise PdlError(f"файл {handle} уже открыт")
        name = re.split(r"[/\\]+", path)[-1]
        if (not name or name in (".", "..") or len(name) > 180
                or re.search(r'[<>:"|?*\x00-\x1f]', name) or name.endswith((".", " "))
                or re.fullmatch(r"CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9]", name.split(".")[0], re.I)):
            raise PdlError("недопустимое имя файла")
        modes = {"W": "w", "WA": "a", "A": "a"}
        if mode.upper() not in modes:
            raise PdlError("поддерживаются режимы W и WA")
        dest = self.directory / name
        if dest.is_symlink() or any(p == dest for _, p in self.handles.values()):
            raise PdlError("файл уже открыт или является ссылкой")
        self.handles[handle] = (dest.open(modes[mode.upper()], encoding="utf-8", newline=""), dest)
        if mode.upper() == "W" or name not in self.file_stats:
            self.file_stats[name] = {"writes": 0, "bytes": dest.stat().st_size, "newlines": 0}
        self.console(f"OPEN FILE {name} → {dest}\n")

    def write(self, handle, text, context=None):
        self.size += len(text.encode("utf-8"))
        if self.size > 10_000_000:
            raise PdlError("достигнут лимит логов одного запуска (10 МБ)")
        if handle is None:
            self.console(text)
            filename = "(console)"
        else:
            if handle not in self.handles:
                raise PdlError(f"файл {handle} не открыт")
            stream, path = self.handles[handle]
            stream.write(text)
            stream.flush()
            filename = path.name
            stats = self.file_stats[filename]
            stats["writes"] += 1
            stats["bytes"] = path.stat().st_size
            stats["newlines"] += text.count("\n")
        if self.write_observer is not None:
            self.write_observer(filename, text, context or {})

    def close(self, handle):
        if handle not in self.handles:
            raise PdlError(f"файл {handle} не открыт")
        stream, path = self.handles.pop(handle)
        stream.close()
        self.console(f"CLOSE FILE {path.name}\n")

    def close_all(self):
        for handle in list(self.handles):
            try:
                self.close(handle)
            except OSError:
                pass


class Machine:
    """Cooperative VM: loop backedges yield to the simulation timer."""
    def __init__(self, program, logs):
        self.program, self.logs = program, logs
        self.values = {"TRUE": True, "FALSE": False, "NL": "\n",
                       "$CNFG_CARE": True, "$PROG_SPD_OVR": 80}
        self.values.update({k: None for k in program.variables})
        self.constants = set()
        self.pc, self.wait, self.wait_motion, self.steps = 0, 0., False, 0
        self.elapsed, self.finished, self.line = 0., False, 0
        self.for_ends = {}
        self.snapshot = None
        self.clock_s = 0.
        self.timer_origin_s = 0.
        for n, name, expr in program.constants:
            self.line = n
            self.values[name] = self.value(expr)
            self.constants.add(name)

    def missing(self, parameter):
        self.logs.note_unavailable(parameter)
        return Unavailable(parameter)

    def system_index(self, array, indices):
        if len(indices) != len(array.dimensions):
            raise PdlError(f"{array.name}: требуется {len(array.dimensions)} индекс(а)")
        numbers = tuple(index_of(i, length)+1 for i,length in zip(indices,array.dimensions))
        if array.name == "$TIMER":
            if self.snapshot is None:
                raise PdlError("$TIMER[1]: нет кадра физической модели")
            return max(0, int(round((self.clock_s-self.timer_origin_s)*1000.)))
        label = array.name + "[" + ",".join(map(str,numbers)) + "]"
        return self.missing(label)

    def value(self, node):
        kind, *a = node
        if kind == "lit":
            return a[0]
        if kind == "var":
            if a[0] in ("ARM_JNTP", "$CRNT_DATA") and self.snapshot is None:
                raise PdlError("нет кадра физической модели для чтения в CONST")
            if a[0] == "ARM_JNTP":
                return tuple(self.snapshot.joints)
            if a[0] == "$CRNT_DATA":
                return ({"MTR_CURR": self.snapshot.currents, "ARM_SIMU": True,
                         **{key: Unavailable("$CRNT_DATA[1]." + key)
                            for key in ("ARM_VEL", "ARM_SPACE", "MOVE_STATE")}},)
            if a[0] in SIM_CONFIG:
                return SIM_CONFIG[a[0]]
            if a[0] == "$ARM_DATA":
                # Keep controller identity codes and overrides distinct from program speed.
                return ({"RB_NAME": "COMAU Rebel-S6 (SIM)", **{
                    key: Unavailable("$ARM_DATA[1]." + key) for key in ARM_UNKNOWN
                }},)
            if a[0] in STATIC_SCALARS:
                return self.missing(a[0])
            if a[0] in STATIC_ARRAYS:
                return SystemArray(a[0], STATIC_ARRAYS[a[0]])
            if a[0] == "$TIMER":
                return SystemArray("$TIMER", (1,))
            v = self.values.get(a[0])
            if v is None:
                raise PdlError(f"не задана переменная {a[0]}")
            return v
        if kind == "call":
            name, nodes = a
            vals = tuple(self.value(x) for x in nodes)
            if name == "ARM_JNTP" and vals in ((), (1,)):
                if self.snapshot is None:
                    raise PdlError("нет кадра физической модели для чтения в CONST")
                return tuple(self.snapshot.joints)
            if name == "POS" and len(vals) == 7 and vals[6] == "" and vals[3:6] == (0,0,0):
                return Position(tuple(finite_number(x) for x in vals[:3]))
            raise PdlError(f"неподдерживаемый вызов {name}")
        if kind == "vector":
            return tuple(finite_number(self.value(x)) for x in a[0])
        if kind == "index":
            seq = self.value(a[0])
            indices = tuple(self.value(i) for i in a[1])
            if isinstance(seq, SystemArray):
                return self.system_index(seq,indices)
            for i in indices:
                if not isinstance(seq, tuple):
                    raise PdlError("индексировать можно JOINTPOS или доступный массив")
                seq = seq[index_of(i,len(seq))]
            return seq
        if kind == "field":
            obj = self.value(a[0])
            if not isinstance(obj, dict) or a[1] not in obj:
                raise PdlError(f"неизвестное поле {a[1]}")
            field = obj[a[1]]
            if isinstance(field, Unavailable):
                return self.missing(field.parameter)
            return field
        if kind == "unary":
            op, n = a
            x = self.value(n)
            return not bool(x) if op == "NOT" else (finite_number(x) if op == "+" else -finite_number(x))
        op, left, right = a
        x = self.value(left)
        if op == "AND":
            return bool(x) and bool(self.value(right))
        if op == "OR":
            return bool(x) or bool(self.value(right))
        y = self.value(right)
        for v in (x,y):
            if isinstance(v, SystemArray):
                raise PdlError(f"{v.name}: укажите индекс массива")
            if isinstance(v, Unavailable):
                raise PdlError(f"{v.parameter}: N/A нельзя сравнивать или использовать в вычислениях")
        if op in ("+", "-", "*", "/", "MOD"):
            return finite_number(BIN[op](finite_number(x), finite_number(y)))
        return BIN[op](x, y)

    def assign(self, target, v):
        if target[0] == "index":
            if target[1][0] != "var":
                raise PdlError("вложенная запись в массив не поддерживается")
            name = target[1][1]
            indices = tuple(self.value(i) for i in target[2])
            if name == "$TIMER":
                if len(indices) != 1 or index_of(indices[0],1) != 0 or self.snapshot is None or integer(v) != 0:
                    raise PdlError("Simulation поддерживает только сброс $TIMER[1] := 0")
                self.timer_origin_s = self.clock_s
                return
            if name in STATIC_ARRAYS:
                raise PdlError(f"{name}: параметр контроллера только для диагностического чтения")
            if len(indices) != 1 or self.program.variables.get(name) != "JOINTPOS":
                raise PdlError("запись разрешена только в одну ось JOINTPOS или сброс TIMER[1]")
            old = list(self.value(target[1]))
            old[index_of(indices[0],len(old))] = finite_number(v)
            return self.assign(("var", name), tuple(old))
        name = target[1]
        if name == "$CNFG_CARE":
            if not isinstance(v, bool):
                raise PdlError("$CNFG_CARE требует BOOLEAN")
            self.logs.console("$CNFG_CARE: принято для совместимости; правила Simulation остаются активны.\n")
        elif name == "$PROG_SPD_OVR":
            v = integer(v)
            if not 1 <= v <= 100:
                raise PdlError("скорость вне 1…100 %")
        else:
            t = self.program.variables.get(name)
            if not t:
                raise PdlError(f"переменная {name} не объявлена или только для чтения")
            if isinstance(v, Unavailable):
                if t not in ("INTEGER","REAL"):
                    raise PdlError(f"{v.parameter}: N/A можно сохранить только для диагностического вывода числа")
                self.values[name] = v
                return
            if t == "INTEGER":
                v = integer(v)
            elif t == "REAL":
                v = float(finite_number(v))
            elif t == "JOINTPOS":
                if not isinstance(v, tuple) or len(v) != 4:
                    raise PdlError("JOINTPOS требует четыре оси")
                v = tuple(finite_number(x) for x in v)
            elif t == "POSITION" and not isinstance(v, Position):
                raise PdlError("ожидается POSITION")
            elif t == "BOOLEAN" and not isinstance(v, bool):
                raise PdlError("ожидается BOOLEAN")
            elif t == "STRING" and not isinstance(v, str):
                raise PdlError("ожидается STRING")
        self.values[name] = v

    @staticmethod
    def format_value(x):
        if isinstance(x, Unavailable):
            return "N/A"
        if isinstance(x, SystemArray):
            raise PdlError(f"{x.name}: укажите индекс массива")
        if isinstance(x, float):
            # Preserve sub-micron differences at nonzero reference positions.
            short = format(x, ".12g")
            return short if float(short) == x else repr(float(x))
        return str(x)

    def tick(self, dt, snapshot, motion_busy, submit):
        if self.finished:
            return
        self.snapshot = snapshot
        self.elapsed += dt
        new_clock = self.elapsed if snapshot.time_s is None else float(snapshot.time_s)
        if not math.isfinite(new_clock) or new_clock < self.clock_s - 1e-9:
            raise PdlError("некорректное физическое время TIMER")
        self.clock_s = new_clock
        if self.elapsed > 3600:
            raise PdlError("достигнут лимит времени программы (1 ч симуляции)")
        if self.wait_motion:
            if motion_busy:
                return
            self.wait_motion = False
        if self.wait > 0:
            self.wait = max(0., self.wait-dt)
            if self.wait > 1e-9:
                return
        try:
            for _ in range(100):
                if self.pc >= len(self.program.code):
                    if motion_busy:
                        return
                    self.finished = True
                    self.logs.close_all()
                    return
                self.steps += 1
                if self.steps > 1_000_000:
                    raise PdlError("достигнут лимит инструкций")
                self.line, op, *a = self.program.code[self.pc]
                pc = self.pc
                self.pc += 1
                if op == "SET":
                    self.assign(a[0], self.value(a[1]))
                elif op == "JF":
                    if not self.value(a[0]):
                        self.pc = a[1]
                elif op in ("JUMP", "GOTO", "BACK"):
                    self.pc = a[0]
                    if self.pc <= pc:
                        return
                elif op == "FOR":
                    name, start, end, exit_pc = a
                    self.assign(("var", name), integer(self.value(start)))
                    limit = integer(self.value(end))
                    self.for_ends[pc] = limit
                    if self.values[name] > limit:
                        self.pc = exit_pc
                        self.for_ends.pop(pc, None)
                elif op == "NEXT":
                    start = a[0]
                    name = self.program.code[start][2]
                    if self.values[name] < self.for_ends[start]:
                        self.assign(("var", name), self.values[name]+1)
                        self.pc = start+1
                        return
                    self.for_ends.pop(start, None)
                elif op == "MOVE":
                    if motion_busy:
                        self.pc = pc
                        return
                    goal = self.value(a[0])
                    if isinstance(goal, tuple) and len(goal) == 2:
                        goal += tuple(snapshot.joints[2:])
                    if not isinstance(goal, Position) and (not isinstance(goal, tuple) or len(goal) != 4 or a[1]):
                        raise PdlError("MOVE: нужны 2/4 координаты осей или POS для LINEAR")
                    if isinstance(goal, tuple):
                        goal = tuple(finite_number(x) for x in goal)
                    submit(Move(goal, self.values["$PROG_SPD_OVR"], a[1], a[2], self.line))
                    self.wait_motion = not a[2]
                    return
                elif op == "DELAY":
                    ms = integer(self.value(a[0]))
                    if ms < 0:
                        raise PdlError("отрицательная DELAY")
                    self.wait = ms/1000
                    return
                elif op == "OPEN":
                    self.logs.open(a[0], self.value(a[1]), self.value(a[2]))
                elif op == "WRITE":
                    self.logs.write(a[0], "".join(self.format_value(self.value(v)) for v in a[1]),
                                    {"line": self.line, "cycle": self.values.get("CYCLE_COUNT"),
                                     "sample_count": self.values.get("SAMPLE_COUNT")})
                elif op == "CLOSE":
                    self.logs.close(a[0])
        except (ValueError, TypeError, ArithmeticError, OSError, KeyError) as exc:
            raise PdlError(f"строка {self.line}: {exc}") from exc


@dataclass
class Motion:
    origin: tuple
    goal: tuple
    speed: float
    linear: bool
    fraction: float = 0.
    settle: float = 0.
    lag_elapsed: float = 0.

    def resume(self, actual):
        self.origin, self.fraction, self.settle, self.lag_elapsed = tuple(actual), 0., 0., 0.

    def update(self, actual, dt, override, limits, xyz, cart):
        if not math.isfinite(dt) or dt <= 0 or not 0 <= override <= 100:
            raise PdlError("некорректный период или override движения")
        duration = nominal_duration(self.origin, self.goal, limits)
        # Dispatch delay is separate from movement progress and uses active
        # physical time. No delay for an already reached unchanged goal.
        if self.origin != self.goal and self.lag_elapsed < START_LAG_S:
            lag_step = min(dt, START_LAG_S-self.lag_elapsed)
            self.lag_elapsed += lag_step
            dt_progress = dt-lag_step
        else:
            dt_progress = dt
        if self.origin == self.goal:
            self.fraction = 1.
        else:
            self.fraction = min(1., self.fraction+dt_progress*override/100*self.speed/100/duration)
        t = blend_fraction(self.fraction)
        def interp(a,b):
            return tuple(x+(y-x)*t for x,y in zip(a,b))
        # Use the requested endpoint exactly, independent of approach direction.
        target = self.goal if self.fraction == 1. else interp(self.origin,self.goal)
        if self.linear:
            point = xyz(self.goal) if self.fraction == 1. else interp(xyz(self.origin),xyz(self.goal))
            target = (*cart(point)[:3],target[3])
        done = self.fraction == 1 and all(abs(x-y) <= .075 for x,y in zip(actual,self.goal))
        if self.fraction == 1 and not done:
            self.settle += dt
            if self.settle > 5:
                raise PdlError("SIM-111 · Позиция не достигнута за 5 секунд")
        return target, done
