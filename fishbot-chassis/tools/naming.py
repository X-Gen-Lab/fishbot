"""Check product declarations without importing ESP-IDF or expanding SDK macros."""
from collections import Counter
import re

from tree_sitter import Language, Parser
import tree_sitter_c

C = Parser(Language(tree_sitter_c.language()))
LOWER = r"[a-z][a-z0-9]*(?:_[a-z0-9]+)*"
UPPER = r"FB_[A-Z][A-Z0-9]*(?:_[A-Z0-9]+)*"
RULES = {
    "object": LOWER,
    "static": "s_" + LOWER,
    "local_function": LOWER,
    "function": r"fb_[a-z][a-z0-9]*_" + LOWER,
    "typedef": "fb_" + LOWER + "_t",
    "constant": UPPER,
    "guard": r"FISHBOT_[A-Z][A-Z0-9_]*_H",
}
DECLARATIONS = {"declaration", "function_definition", "type_definition",
                "parameter_declaration", "field_declaration"}


def declarations(node):
    if node.type in {"enumerator", "preproc_def", "preproc_function_def"}:
        name = node.child_by_field_name("name")
        guard = (node.type == "preproc_def" and node.parent.type == "preproc_ifdef"
                 and node.parent.child_by_field_name("name").text == name.text)
        yield "guard" if guard else "constant", name
    if node.type in DECLARATIONS:
        static = any(c.type == "storage_class_specifier" and c.text == b"static"
                     for c in node.named_children)
        for name in node.children_by_field_name("declarator"):
            # The closest operator to the identifier distinguishes a function
            # returning a pointer from a variable holding a function pointer.
            while name.type not in {"identifier", "type_identifier", "field_identifier"}:
                if name.type == "parenthesized_declarator":
                    name = name.named_children[0]
                else:
                    name = name.child_by_field_name("declarator")
                if name is None:
                    break  # Unnamed argument in a prototype.
            if name is None:
                continue
            if node.type == "type_definition":
                kind = "typedef"
            elif name.parent.type == "function_declarator":
                kind = "local_function" if static else "function"
            else:
                kind = "static" if static else "object"
            yield kind, name
    for child in node.named_children:
        yield from declarations(child)


def check(path, body):
    # Ignore only the two C++ linkage lines. Keep original line numbers.
    source = re.sub(r'#ifdef __cplusplus\n(?:extern "C" \{|\})\n#endif',
                    "\n\n", body)
    tree = C.parse(source.encode())
    if tree.root_node.has_error:
        raise ValueError(f"{path}: cannot parse C declarations")
    if path.suffix == ".h":
        guard = f"FISHBOT_{path.stem.upper()}_H"
        if f"#ifndef {guard}\n#define {guard}\n" not in body:
            raise ValueError(f"{path}: expected guard {guard}")
    counts = Counter()
    for kind, item in declarations(tree.root_node):
        name = item.text.decode()
        entry = path.name == "main.c" and kind == "function" and name == "app_main"
        if not entry and not re.fullmatch(RULES[kind], name):
            raise ValueError(f"{path}:{item.start_point.row + 1}: {kind} {name}")
        if kind in {"function", "local_function"} and "include" in path.parts:
            declaration = item.parent
            while declaration.type not in DECLARATIONS:
                declaration = declaration.parent
            doc = declaration.prev_named_sibling
            if not doc or doc.type != "comment" or b"\\brief" not in doc.text:
                raise ValueError(f"{path}: missing Doxygen brief for {name}")
        counts[kind] += 1
    return counts


def negative_cases(path):
    samples = (
        ("static int s_good, bad;", "static bad"),
        ("void fb_board_start(void) { static int bad[2]; }", "static bad"),
        ("int (*bad(void))[4];", "function bad"),
        ("typedef void (*bad)(void);", "typedef bad"),
        ("enum { FB_OK, bad };", "constant bad"),
        ("#define Bad 1\n", "constant Bad"),
        ("struct item { int badName; };", "object badName"),
        ("static void Bad(int x);", "local_function Bad"),
        ("void fb_drive_write(int Bad);", "object Bad"),
    )
    for source, expected in samples:
        try:
            check(path, source)
        except ValueError as exc:
            if str(exc).endswith(": " + expected):
                continue
            raise
        raise ValueError(f"undetected naming error: {source}")
    return len(samples)
