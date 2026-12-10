#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Syntax-check Klipper C helper files with pycparser (no gcc needed).

Strips/stubs Klipper-specific macros and includes, then parses.  This catches
syntax/brace/declaration errors in C edits made on a machine without a C
toolchain.  It does NOT check semantics or compile to object code.
"""
import os
import re
import sys
from pycparser import c_parser, c_ast

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
CROOT = os.path.join(ROOT, 'klippy', 'chelper')

# Type/struct stubs as plain C (no preprocessor directives - CParser can't handle them).
STUB = r"""
struct list_node { struct list_node *next, *prev; };
struct list_head { struct list_node root; };
struct coord {
    union { struct { double x, y, z; }; double axis[3]; };
};
struct move {
    double print_time, move_t;
    double start_v, half_accel;
    struct coord start_pos, axes_r;
    struct list_node node;
};
struct trapq { struct list_head moves, history; };
struct pull_move {
    double print_time, move_t, start_v, accel;
    double start_x, start_y, start_z, x_r, y_r, z_r;
};
struct stepper_kinematics {
    double (*calc_position_cb)(struct stepper_kinematics *, struct move *, double);
    int active_flags;
    double commanded_pos;
};
double move_get_coord(struct move *m, double move_time);
double copysign(double, double);
double sin(double), cos(double), sqrt(double), asin(double), atan(double);
void *malloc(unsigned long);
void memset(void *, int, unsigned long);
"""


def preprocess(src):
    # Strip C comments
    src = re.sub(r'/\*.*?\*/', '', src, flags=re.S)
    src = re.sub(r'//[^\n]*', '', src)
    # Drop preprocessor directives
    src = re.sub(r'^\s*#.*$', '', src, flags=re.M)
    # __visible is an empty attribute macro
    src = src.replace('__visible', '')
    src = src.replace('noinline', '')
    # container_of(ptr, type, member) -> ((type*)0)   (simple paren-aware)
    src = re.sub(r'container_of\s*\(([^,]+),\s*([^,]+),\s*[^)]+\)',
                 r'((\2 *)0)', src)
    # list_for_each_entry(pos, head, member) -> for loop over a null pointer
    src = re.sub(r'list_for_each_entry_reverse\s*\([^)]*\)',
                 'for (m=(void*)0; m; m=(void*)0)', src)
    src = re.sub(r'list_for_each_entry\s*\([^)]*\)',
                 'for (m=(void*)0; m; m=(void*)0)', src)
    return src


def check(path):
    with open(path, 'r', encoding='utf-8') as f:
        src = f.read()
    src = preprocess(src)
    full = STUB + "\n" + src
    parser = c_parser.CParser()
    try:
        ast = parser.parse(full, filename=os.path.basename(path))
    except Exception as e:
        print("  FAIL  %s: %s" % (os.path.basename(path), e))
        return False
    funcs = [n.decl.name for n in ast.ext
             if isinstance(n, c_ast.FuncDef) and n.decl]
    print("  PASS  %s parsed (%d funcs: %s)"
          % (os.path.basename(path), len(funcs), ", ".join(funcs[:8])))
    return True


if __name__ == '__main__':
    targets = sys.argv[1:] or [
        os.path.join(CROOT, 'kin_rss6.c'),
    ]
    ok = all(check(p) for p in targets)
    print("RESULT:", "OK" if ok else "FAIL")
    sys.exit(0 if ok else 1)
