#!/usr/bin/env python3
"""Writes a 4096-byte (one flash sector) file of 0xFF bytes — i.e. what
erased flash reads back as. Used to build a standalone "erase A/B boot
flag" .uf2: flashing it wipes the flag sector back to blank, which
boot_redirect_maybe_jump() (see boot_redirect.c) always treats as "no
flag set — just boot normally." This is deliberately independent of the
A/B auto-rollback logic itself, as an absolute last resort in case that
logic ever has its own bug — BOOTSEL access to this file must keep
working no matter what the rest of the firmware does.
"""
import sys

out_path = sys.argv[1]
with open(out_path, "wb") as f:
    f.write(b"\xff" * 4096)
