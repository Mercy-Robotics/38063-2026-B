"""Safe evaluator for CAD module constants (CONFIG-GEN.md 5.4). Standard library only.

The CAD modules in cad/assemblies/*.py are read as TEXT and never imported. This walks each module's top-level
Assign and AnnAssign statements in file order and keeps a table of the names it could evaluate.

Allowed: number, string, bool, and None constants; tuples, lists, dicts (literals and dict(...) with keyword
arguments); names already in the table; unary - and +; binary + - * / // ** %; calls to math.sin cos tan atan2
radians degrees sqrt hypot pi, round, abs, min, max, float, int, tuple, list, len; tuple(<expr> for k in range(n))
and the same over a literal tuple; subscripts of evaluated values; tuple unpacking (HOOD_STOW, HOOD_MIN = 80.0, 45.0).
Also allowed, because they stay pure over evaluated values: comparisons, `a if c else b`, and `and` / `or`.

CAD variant switches: exactly the pattern os.environ.get("QB_X", "d").strip().lower() or "d" returns the default "d"
and records the variant.

Record functions: a top-level `def f(a, b, c=""):` whose body is only a docstring and one `return <expr>` (for example
wiring.py's `def C(cid, what, a, b, fn, cond, gpm, note=""): return dict(id=cid, ...)`) may be called; its return
expression is evaluated with the same rules over its arguments, so CABLES = [C(...), ...] evaluates.

Anything else (attribute calls, other function calls, Path, np.*) marks the assigned name UNREACHABLE; asking for an
UNREACHABLE name raises Unreachable ("use cad_call or carried"). The variant pattern also accepts `_os` (turret.py
imports os as _os).
"""

import ast
import math

_MATH_FUNCS = {
    "sin": math.sin, "cos": math.cos, "tan": math.tan, "atan2": math.atan2, "radians": math.radians,
    "degrees": math.degrees, "sqrt": math.sqrt, "hypot": math.hypot,
}
_BUILTINS = {
    "round": round, "abs": abs, "min": min, "max": max, "float": float, "int": int, "tuple": tuple, "list": list,
    "len": len,
}
_BINOPS = {
    ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b,
    ast.Div: lambda a, b: a / b, ast.FloorDiv: lambda a, b: a // b, ast.Pow: lambda a, b: a ** b,
    ast.Mod: lambda a, b: a % b,
}
_CMPOPS = {
    ast.Eq: lambda a, b: a == b, ast.NotEq: lambda a, b: a != b, ast.Lt: lambda a, b: a < b,
    ast.LtE: lambda a, b: a <= b, ast.Gt: lambda a, b: a > b, ast.GtE: lambda a, b: a >= b,
    ast.In: lambda a, b: a in b, ast.NotIn: lambda a, b: a not in b,
}


class Unreachable(Exception):
    """An expression the evaluator does not allow, or a name it could not evaluate."""


class ModuleTable:
    """The result of evaluating one module: values, unreachable names with reasons, and CAD variant switches."""

    def __init__(self, filename):
        self.filename = filename
        self.values = {}
        self.unreachable = {}
        self.variants = {}
        self.functions = {}

    def get(self, name):
        if name in self.values:
            return self.values[name]
        if name in self.unreachable:
            raise Unreachable("%s#%s is UNREACHABLE (%s): use cad_call or carried"
                              % (self.filename, name, self.unreachable[name]))
        raise KeyError("%s has no top-level name %s" % (self.filename, name))


def _is_variant_pattern(node):
    """os.environ.get("QB_X", "d").strip().lower() or "d" -> ("QB_X", "d"), else None."""
    if not (isinstance(node, ast.BoolOp) and isinstance(node.op, ast.Or) and len(node.values) == 2):
        return None
    call, fallback = node.values
    if not (isinstance(fallback, ast.Constant) and isinstance(fallback.value, str)):
        return None
    chain = []
    cur = call
    while isinstance(cur, ast.Call) and isinstance(cur.func, ast.Attribute):
        chain.append((cur.func.attr, cur.args))
        cur = cur.func.value
    if not (isinstance(cur, ast.Attribute) and cur.attr == "environ"
            and isinstance(cur.value, ast.Name) and cur.value.id in ("os", "_os")):
        return None
    chain.reverse()
    if [c[0] for c in chain] != ["get", "strip", "lower"]:
        return None
    args = chain[0][1]
    if len(args) != 2 or not all(isinstance(a, ast.Constant) and isinstance(a.value, str) for a in args):
        return None
    name, default = args[0].value, args[1].value
    if not name.startswith("QB_") or default != fallback.value:
        return None
    return name, default


class _Evaluator:
    def __init__(self, table):
        self.table = table
        self.locals = {}

    def ev(self, node):
        method = getattr(self, "_" + type(node).__name__, None)
        if method is None:
            raise Unreachable("%s not allowed" % type(node).__name__)
        return method(node)

    def _Constant(self, node):
        if isinstance(node.value, (int, float, str, bool)) or node.value is None:
            return node.value
        raise Unreachable("constant of type %s" % type(node.value).__name__)

    def _Tuple(self, node):
        return tuple(self.ev(e) for e in node.elts)

    def _List(self, node):
        return [self.ev(e) for e in node.elts]

    def _Dict(self, node):
        out = {}
        for k, v in zip(node.keys, node.values):
            if k is None:
                raise Unreachable("dict ** spread")
            out[self.ev(k)] = self.ev(v)
        return out

    def _Name(self, node):
        if node.id in self.locals:
            return self.locals[node.id]
        if node.id in self.table.values:
            return self.table.values[node.id]
        if node.id in ("True", "False", "None"):
            return {"True": True, "False": False, "None": None}[node.id]
        raise Unreachable("name %s is not evaluated" % node.id)

    def _UnaryOp(self, node):
        val = self.ev(node.operand)
        if isinstance(node.op, ast.USub):
            return -val
        if isinstance(node.op, ast.UAdd):
            return +val
        if isinstance(node.op, ast.Not):
            return not val
        raise Unreachable("unary operator %s" % type(node.op).__name__)

    def _BinOp(self, node):
        op = _BINOPS.get(type(node.op))
        if op is None:
            raise Unreachable("binary operator %s" % type(node.op).__name__)
        left, right = self.ev(node.left), self.ev(node.right)
        if isinstance(left, str) or isinstance(right, str):
            if not (isinstance(node.op, ast.Add) and isinstance(left, str) and isinstance(right, str)):
                raise Unreachable("string formatting")
        return op(left, right)

    def _Compare(self, node):
        left = self.ev(node.left)
        for op, comp in zip(node.ops, node.comparators):
            fn = _CMPOPS.get(type(op))
            if fn is None:
                raise Unreachable("comparison %s" % type(op).__name__)
            right = self.ev(comp)
            if not fn(left, right):
                return False
            left = right
        return True

    def _IfExp(self, node):
        return self.ev(node.body) if self.ev(node.test) else self.ev(node.orelse)

    def _BoolOp(self, node):
        variant = _is_variant_pattern(node)
        if variant is not None:
            self.table.variants[variant[0]] = variant[1]
            return variant[1]
        if isinstance(node.op, ast.And):
            val = True
            for v in node.values:
                val = self.ev(v)
                if not val:
                    return val
            return val
        val = False
        for v in node.values:
            val = self.ev(v)
            if val:
                return val
        return val

    def _Subscript(self, node):
        base = self.ev(node.value)
        sl = node.slice
        if isinstance(sl, ast.Slice):
            lo = self.ev(sl.lower) if sl.lower is not None else None
            hi = self.ev(sl.upper) if sl.upper is not None else None
            st = self.ev(sl.step) if sl.step is not None else None
            return base[lo:hi:st]
        return base[self.ev(sl)]

    def _Attribute(self, node):
        if isinstance(node.value, ast.Name) and node.value.id == "math" and node.attr == "pi":
            return math.pi
        raise Unreachable("attribute %s" % node.attr)

    def _Call(self, node):
        func = node.func
        if isinstance(func, ast.Attribute) and isinstance(func.value, ast.Name) and func.value.id == "math":
            fn = _MATH_FUNCS.get(func.attr)
            if fn is None:
                raise Unreachable("math.%s" % func.attr)
            if node.keywords:
                raise Unreachable("keywords in math call")
            return fn(*[self.ev(a) for a in node.args])
        if not isinstance(func, ast.Name):
            raise Unreachable("call of %s" % type(func).__name__)
        if func.id == "dict":
            if node.args:
                raise Unreachable("dict(...) with positional arguments")
            out = {}
            for kw in node.keywords:
                if kw.arg is None:
                    raise Unreachable("dict(**...)")
                out[kw.arg] = self.ev(kw.value)
            return out
        if func.id in self.table.functions and func.id not in self.locals:
            return self._record_call(self.table.functions[func.id], node)
        fn = _BUILTINS.get(func.id)
        if fn is None:
            raise Unreachable("call of %s" % func.id)
        if node.keywords:
            raise Unreachable("keywords in %s call" % func.id)
        if func.id in ("tuple", "list") and len(node.args) == 1 and isinstance(node.args[0], ast.GeneratorExp):
            return fn(self._generator(node.args[0]))
        return fn(*[self.ev(a) for a in node.args])

    def _record_call(self, fdef, node):
        params, defaults, body = fdef
        if len(node.args) > len(params):
            raise Unreachable("too many arguments")
        bound = {}
        for name, arg in zip(params, node.args):
            bound[name] = self.ev(arg)
        for kw in node.keywords:
            if kw.arg is None or kw.arg not in params or kw.arg in bound:
                raise Unreachable("bad keyword argument")
            bound[kw.arg] = self.ev(kw.value)
        for name in params:
            if name not in bound:
                if name not in defaults:
                    raise Unreachable("missing argument %s" % name)
                bound[name] = defaults[name]
        inner = _Evaluator(self.table)
        inner.locals = bound
        return inner.ev(body)

    def _generator(self, gen):
        if len(gen.generators) != 1:
            raise Unreachable("nested comprehension")
        comp = gen.generators[0]
        if comp.ifs or comp.is_async or not isinstance(comp.target, ast.Name):
            raise Unreachable("comprehension with if, async, or unpacking")
        it = comp.iter
        if (isinstance(it, ast.Call) and isinstance(it.func, ast.Name) and it.func.id == "range"
                and not it.keywords and 1 <= len(it.args) <= 3):
            seq = range(*[int(self.ev(a)) for a in it.args])
        else:
            seq = self.ev(it)
            if not isinstance(seq, (tuple, list)):
                raise Unreachable("comprehension over a non-sequence")
        out = []
        name = comp.target.id
        saved = self.locals.get(name, _MISSING)
        try:
            for item in seq:
                self.locals[name] = item
                out.append(self.ev(gen.elt))
        finally:
            if saved is _MISSING:
                self.locals.pop(name, None)
            else:
                self.locals[name] = saved
        return out


_MISSING = object()


def _assign_targets(table, target, value, ok, reason):
    if isinstance(target, ast.Name):
        if ok:
            table.values[target.id] = value
            table.unreachable.pop(target.id, None)
        else:
            table.values.pop(target.id, None)
            table.unreachable[target.id] = reason
    elif isinstance(target, (ast.Tuple, ast.List)):
        if ok and isinstance(value, (tuple, list)) and len(value) == len(target.elts):
            for t, v in zip(target.elts, value):
                _assign_targets(table, t, v, True, None)
        else:
            for t in target.elts:
                _assign_targets(table, t, None, False, reason or "unpacking mismatch")
    # Subscript and attribute targets (X["a"] = 1) change an existing value: mark the base unreachable.
    elif isinstance(target, ast.Subscript) and isinstance(target.value, ast.Name):
        table.values.pop(target.value.id, None)
        table.unreachable[target.value.id] = "changed by a subscript assignment"


def _maybe_record_function(table, fdef):
    """Register `def f(params): [docstring] return <expr>` as a record function (plain positional parameters with
    constant defaults only; no *args, **kwargs, keyword-only, or decorators)."""
    table.functions.pop(fdef.name, None)
    a = fdef.args
    if fdef.decorator_list or a.vararg or a.kwarg or a.kwonlyargs or getattr(a, "posonlyargs", []):
        return
    body = list(fdef.body)
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) \
            and isinstance(body[0].value.value, str):
        body = body[1:]
    if len(body) != 1 or not isinstance(body[0], ast.Return) or body[0].value is None:
        return
    params = [p.arg for p in a.args]
    defaults = {}
    for p, d in zip(params[len(params) - len(a.defaults):], a.defaults):
        try:
            defaults[p] = _Evaluator(ModuleTable("<defaults>")).ev(d)
        except Unreachable:
            return
    table.functions[fdef.name] = (params, defaults, body[0].value)


def evaluate_source(text, filename="<cad>"):
    """Evaluate the top-level assignments of a module's source text. Returns a ModuleTable."""
    tree = ast.parse(text, filename=filename)
    table = ModuleTable(filename)
    for stmt in tree.body:
        if isinstance(stmt, ast.FunctionDef):
            _maybe_record_function(table, stmt)
            continue
        if isinstance(stmt, ast.Assign):
            targets, value_node = stmt.targets, stmt.value
        elif isinstance(stmt, ast.AnnAssign) and stmt.value is not None:
            targets, value_node = [stmt.target], stmt.value
        elif isinstance(stmt, ast.AugAssign) and isinstance(stmt.target, ast.Name):
            table.values.pop(stmt.target.id, None)
            table.unreachable[stmt.target.id] = "changed by an augmented assignment"
            continue
        else:
            continue
        try:
            value, ok, reason = _Evaluator(table).ev(value_node), True, None
        except Unreachable as exc:
            value, ok, reason = None, False, str(exc)
        except (ArithmeticError, TypeError, ValueError, IndexError, KeyError) as exc:
            value, ok, reason = None, False, "%s: %s" % (type(exc).__name__, exc)
        for target in targets:
            _assign_targets(table, target, value, ok, reason)
    return table


def evaluate_file(path, display_name=None):
    with open(path, "r", encoding="utf-8") as handle:
        return evaluate_source(handle.read(), display_name or path)


def lookup(table, name, path=None):
    """table.get(name) then index by each element of path (list of keys or indexes)."""
    value = table.get(name)
    for part in path or []:
        try:
            value = value[part]
        except (KeyError, IndexError, TypeError):
            raise KeyError("%s#%s has no element %r" % (table.filename, name, part))
    return value
