#!/usr/bin/env python3
"""
Lightweight, dependency-free HTML/CSS/JS minifier for WiCAN firmware web assets.
Reduces raw HTML/CSS/JS size to optimize firmware binary flash usage.

Before minifying, board-specific blocks are resolved so one source page can
serve every board variant. The markers are comments in the page's own syntax:

    <!-- CAN_BUS_COUNT > 1 -->
    ...multi-bus markup...
    <!-- /CAN_BUS_COUNT > 1 -->

    /* HW_HAS_CAR_ON_SENSE */
    ...script for boards with the car-on sense pin...
    /* /HW_HAS_CAR_ON_SENSE */

The text between the comment delimiters is a condition. It may be a name such
as `eb-fd` (passed as -Deb-fd=1 or -Deb-fd=0) or an expression over integer
macros (passed as -DNAME=VALUE), defined(NAME), parentheses, and the usual C
operators: && || ! == != < <= > >= + - * / %. The older #if/#ifdef/#ifndef/
#elif/#else/#endif line directives are still accepted.

Usage:
    python tools/minify_html.py [-DNAME=VALUE ...] [src] [dst]
"""

import argparse
import gzip
import os
import re
import sys


class PreprocessError(ValueError):
    """Raised for malformed expressions or unbalanced conditionals."""


_IDENT_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*\Z")
_TOKEN_RE = re.compile(
    r"(?P<number>0[xX][0-9a-fA-F]+|\d+)"
    r"|(?P<ident>[A-Za-z_][A-Za-z0-9_]*)"
    r"|(?P<op>&&|\|\||==|!=|<=|>=|[()!<>+\-*/%])"
)
_DIRECTIVE_RE = re.compile(r"#\s*([A-Za-z_][A-Za-z0-9_]*)(.*)\Z", re.DOTALL)
_CONDITIONAL_DIRECTIVES = {"if", "ifdef", "ifndef", "elif", "else", "endif"}
_DEFINE_NAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*\Z")
_HTML_MARKER_RE = re.compile(r"<!--\s*(.*?)\s*-->\Z", re.DOTALL)
_SCRIPT_MARKER_RE = re.compile(r"/\*\s*(.*?)\s*\*/\Z", re.DOTALL)


def _strip_expression_comments(expression):
    expression = re.sub(r"/\*.*?\*/", " ", expression, flags=re.DOTALL)
    return re.sub(r"//.*", "", expression)


def _tokenize(expression):
    tokens = []
    pos = 0
    while pos < len(expression):
        if expression[pos].isspace():
            pos += 1
            continue
        match = _TOKEN_RE.match(expression, pos)
        if not match:
            raise PreprocessError(
                f"unexpected character {expression[pos]!r} in expression {expression!r}"
            )
        tokens.append((match.lastgroup, match.group(match.lastgroup)))
        pos = match.end()
    return tokens


class _ExpressionParser:
    """Recursive-descent evaluator for the subset of C used by #if."""

    def __init__(self, expression, defines):
        self.expression = expression
        self.tokens = _tokenize(expression)
        self.pos = 0
        self.defines = defines

    def parse(self):
        value = self._logical_or()
        if self.pos != len(self.tokens):
            raise PreprocessError(
                f"unexpected token {self.tokens[self.pos][1]!r} "
                f"in expression {self.expression!r}"
            )
        return value

    def _peek(self):
        if self.pos < len(self.tokens):
            return self.tokens[self.pos]
        return None, None

    def _take(self):
        token = self.tokens[self.pos]
        self.pos += 1
        return token

    def _accept(self, text):
        if self._peek()[1] == text:
            self.pos += 1
            return True
        return False

    def _expect(self, text):
        if not self._accept(text):
            raise PreprocessError(
                f"expected {text!r} in expression {self.expression!r}"
            )

    def _logical_or(self):
        value = self._logical_and()
        while self._accept("||"):
            rhs = self._logical_and()
            value = int(bool(value) or bool(rhs))
        return value

    def _logical_and(self):
        value = self._equality()
        while self._accept("&&"):
            rhs = self._equality()
            value = int(bool(value) and bool(rhs))
        return value

    def _equality(self):
        value = self._relational()
        while True:
            if self._accept("=="):
                value = int(value == self._relational())
            elif self._accept("!="):
                value = int(value != self._relational())
            else:
                return value

    def _relational(self):
        value = self._additive()
        while True:
            if self._accept("<="):
                value = int(value <= self._additive())
            elif self._accept(">="):
                value = int(value >= self._additive())
            elif self._accept("<"):
                value = int(value < self._additive())
            elif self._accept(">"):
                value = int(value > self._additive())
            else:
                return value

    def _additive(self):
        value = self._multiplicative()
        while True:
            if self._accept("+"):
                value += self._multiplicative()
            elif self._accept("-"):
                value -= self._multiplicative()
            else:
                return value

    def _multiplicative(self):
        value = self._unary()
        while True:
            if self._accept("*"):
                value *= self._unary()
            elif self._accept("/"):
                divisor = self._unary()
                if divisor == 0:
                    raise PreprocessError(
                        f"division by zero in expression {self.expression!r}"
                    )
                value = int(value / divisor)
            elif self._accept("%"):
                divisor = self._unary()
                if divisor == 0:
                    raise PreprocessError(
                        f"division by zero in expression {self.expression!r}"
                    )
                value = value - int(value / divisor) * divisor
            else:
                return value

    def _unary(self):
        if self._accept("!"):
            return int(not self._unary())
        if self._accept("-"):
            return -self._unary()
        if self._accept("+"):
            return self._unary()
        if self._peek()[1] == "defined":
            self._take()
            if self._accept("("):
                name = self._expect_name()
                self._expect(")")
            else:
                name = self._expect_name()
            return int(name in self.defines)
        return self._primary()

    def _expect_name(self):
        kind, name = self._peek()
        if kind != "ident":
            raise PreprocessError(
                f"expected a macro name in expression {self.expression!r}"
            )
        self._take()
        return name

    def _primary(self):
        kind, text = self._peek()
        if kind == "number":
            self._take()
            return int(text, 0)
        if kind == "ident":
            self._take()
            return self.defines.get(text, 0)
        if self._accept("("):
            value = self._logical_or()
            self._expect(")")
            return value
        raise PreprocessError(
            "unexpected end of expression"
            if text is None
            else f"unexpected token {text!r} in expression {self.expression!r}"
        )


def evaluate_expression(expression, defines):
    expression = _strip_expression_comments(expression).strip()
    if not expression:
        raise PreprocessError("empty conditional expression")
    if expression in defines:
        return defines[expression]
    return _ExpressionParser(expression, defines).parse()


def _marker_comment(text, defines):
    """Return (condition, closing) for a board marker comment, else None."""
    match = _HTML_MARKER_RE.fullmatch(text) or _SCRIPT_MARKER_RE.fullmatch(text)
    if not match:
        return None
    body = match.group(1).strip()
    if body.startswith("/"):
        condition = body[1:].strip()
        return (condition, True) if condition else None
    try:
        evaluate_expression(body, defines)
    except PreprocessError:
        return None
    return body, False


def _condition_label(expression):
    return " ".join(expression.split())


def preprocess_html(content, defines=None, src_path="<input>"):
    """Resolve marker comments and #if...#endif blocks, dropping inactive lines."""
    defines = dict(defines or {})
    output = []
    # Each entry:
    # [parent_active, branch_taken, active, saw_else, opening_line, label, kind]
    stack = []

    def is_active():
        return not stack or stack[-1][2]

    def fail(lineno, message):
        raise PreprocessError(f"{src_path}:{lineno}: {message}")

    def evaluate_at(lineno, expression):
        try:
            return bool(evaluate_expression(expression, defines))
        except PreprocessError as exc:
            fail(lineno, str(exc))

    for lineno, line in enumerate(content.splitlines(keepends=True), 1):
        text = line.strip()

        marker = _marker_comment(text, defines)
        if marker is not None:
            condition_text, closing = marker
            if closing:
                if (
                    not stack
                    or stack[-1][6] != "marker"
                    or stack[-1][5] != _condition_label(condition_text)
                ):
                    fail(lineno, f"marker '/{condition_text}' closes no matching marker")
                stack.pop()
            else:
                parent_active = is_active()
                condition = (
                    evaluate_at(lineno, condition_text) if parent_active else False
                )
                stack.append(
                    [parent_active, condition, condition, True, lineno,
                     _condition_label(condition_text), "marker"]
                )
            continue

        match = _DIRECTIVE_RE.fullmatch(text) if text.startswith("#") else None
        if not match or match.group(1) not in _CONDITIONAL_DIRECTIVES:
            if is_active():
                output.append(line)
            continue

        directive = match.group(1)
        argument = match.group(2).strip()

        if directive in ("if", "ifdef", "ifndef"):
            parent_active = is_active()
            if directive == "if":
                if not argument:
                    fail(lineno, "missing expression after #if")
                condition = (
                    evaluate_at(lineno, argument) if parent_active else False
                )
            else:
                if not _IDENT_RE.fullmatch(argument):
                    fail(lineno, f"expected a macro name after #{directive}")
                is_defined = argument in defines
                condition = is_defined if directive == "ifdef" else not is_defined
                condition = condition and parent_active
            stack.append(
                [parent_active, condition, condition, False, lineno, None, "if"]
            )

        elif directive in ("elif", "else"):
            if not stack:
                fail(lineno, f"#{directive} without #if")
            if stack[-1][6] != "if":
                fail(lineno, f"#{directive} inside marker '{stack[-1][5]}'")
            entry = stack[-1]
            if directive == "elif":
                if entry[3]:
                    fail(lineno, "#elif after #else")
                if not argument:
                    fail(lineno, "missing expression after #elif")
                condition = False
                if entry[0] and not entry[1]:
                    condition = evaluate_at(lineno, argument)
                entry[2] = entry[0] and not entry[1] and condition
                entry[1] = entry[1] or condition
            else:
                if entry[3]:
                    fail(lineno, "duplicate #else")
                entry[2] = entry[0] and not entry[1]
                entry[1] = True
                entry[3] = True

        else:  # endif
            if not stack:
                fail(lineno, "#endif without #if")
            if stack[-1][6] != "if":
                fail(lineno, f"#endif cannot close marker '{stack[-1][5]}'")
            stack.pop()

    if stack:
        entry = stack[-1]
        if entry[6] == "marker":
            fail(entry[4], f"unterminated marker '{entry[5]}'")
        fail(entry[4], "unterminated #if")
    return "".join(output)


def minify_html(src_path, dst_path, defines=None):
    if not os.path.exists(src_path):
        print(f"Error: Source file {src_path} not found.")
        sys.exit(1)

    with open(src_path, "r", encoding="utf-8") as f:
        content = f.read()

    # 0. Resolve board-specific marker comments before touching the markup
    content = preprocess_html(content, defines, src_path)

    # 1. Remove HTML comments
    content = re.sub(r'<!--(?!\[if).*?-->', '', content, flags=re.DOTALL)

    # 2. Minify embedded <style> blocks
    def minify_css(match):
        css = match.group(1)
        css = re.sub(r'/\*.*?\*/', '', css, flags=re.DOTALL)
        css = re.sub(r'\s+', ' ', css)
        css = re.sub(r'\s*([\{\}:;,])\s*', r'\1', css)
        return f'<style>{css.strip()}</style>'

    content = re.sub(r'<style[^>]*>(.*?)</style>', minify_css, content, flags=re.DOTALL)

    # 3. Minify embedded <script> blocks
    def minify_js(match):
        js = match.group(1)
        # Strip multi-line comments
        js = re.sub(r'/\*.*?\*/', '', js, flags=re.DOTALL)
        lines = []
        for line in js.splitlines():
            l = line.strip()
            if not l:
                continue
            # Strip pure single-line comment lines
            if l.startswith('//'):
                continue
            lines.append(l)
        return f'<script>\n' + '\n'.join(lines) + '\n</script>'

    content = re.sub(r'<script[^>]*>(.*?)</script>', minify_js, content, flags=re.DOTALL)

    # 4. Collapse consecutive blank lines and redundant whitespace in HTML markup
    lines = [line.strip() for line in content.splitlines() if line.strip()]
    minified = '\n'.join(lines)

    with open(dst_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(minified)

    # Also emit a gzip copy for embedding in the firmware; the browser
    # decompresses it, so the device only pays flash and wire time.
    gz_path = dst_path + ".gz"
    with open(dst_path, "rb") as f_in, gzip.open(gz_path, "wb", compresslevel=9) as f_out:
        f_out.write(f_in.read())

    orig_sz = os.path.getsize(src_path)
    min_sz = os.path.getsize(dst_path)
    gz_sz = os.path.getsize(gz_path)
    min_saved = orig_sz - min_sz
    min_pct = (min_saved / orig_sz) * 100 if orig_sz > 0 else 0
    gz_saved = min_sz - gz_sz
    gz_pct = (gz_saved / min_sz) * 100 if min_sz > 0 else 0
    print(f"Minified {src_path} -> {dst_path}: {orig_sz:,} B -> {min_sz:,} B (Saved {min_saved:,} B / {min_saved/1024:.1f} KB, -{min_pct:.1f}%)")
    print(f"Gzipped  {dst_path} -> {gz_path}: {min_sz:,} B -> {gz_sz:,} B (Saved {gz_saved:,} B / {gz_saved/1024:.1f} KB, -{gz_pct:.1f}%)")


def _parse_define(value):
    name, separator, raw_value = value.partition("=")
    name = name.strip()
    if not _DEFINE_NAME_RE.fullmatch(name):
        raise argparse.ArgumentTypeError(f"invalid define name {name!r}")
    if not separator or not raw_value.strip():
        return name, 1
    try:
        return name, int(raw_value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"invalid integer for {name}: {raw_value!r}"
        ) from exc


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Resolve board markers and minify the WiCAN web UI."
    )
    parser.add_argument(
        "-D",
        "--define",
        action="append",
        default=[],
        type=_parse_define,
        metavar="NAME[=VALUE]",
        help="define a macro or flag for the marker conditions (default value: 1); repeatable",
    )
    parser.add_argument(
        "src", nargs="?", default="main/homepage_full.html", help="input HTML"
    )
    parser.add_argument(
        "dst", nargs="?", default="main/homepage.html", help="output HTML"
    )
    args = parser.parse_args(argv)

    try:
        minify_html(args.src, args.dst, dict(args.define))
    except PreprocessError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
