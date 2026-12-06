#!/usr/bin/env python3
"""Merges two or more .uf2 files into ONE continuously numbered UF2 image.

Usage: ConcatUf2.py <out.uf2> <in1.uf2> [<in2.uf2> ...]

UF2 blocks are self-describing (each 512-byte block carries its own
target flash address), so one file can hold blocks for several address
ranges — here Slot A + Slot B, the single combined release file.

Plain byte concatenation is NOT enough for BOOTSEL drag-and-drop: the
RP2040 boot ROM (pico-bootrom-rp2040, virtual_disk.c) tracks one download
by its num_blocks and a bitmap of block_no values. Two concatenated
images with the same block count (both slots normally are) look like one
image to it: it writes the first, skips every block of the second as a
"duplicate" block_no, and reboots 1s after the first completes — Slot B
was never written. (With different counts, each new count resets the
download and the reboot still fires after the first image.)

So every block is renumbered here: block_no 0..N-1 across all inputs,
num_blocks = N in every block. The boot ROM then writes all of them and
reboots only after the last one.

The web upload path takes just one slot's blocks out of this file and
renumbers those 0..n-1 again before sending (index.html,
renumberBlocks()), since the device (flash_upload.c) expects one complete
image starting at block 0.
"""
import struct
import sys

UF2_BLOCK_SIZE = 512
UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30

out_path = sys.argv[1]
in_paths = sys.argv[2:]

blocks = []
for p in in_paths:
    with open(p, "rb") as f:
        data = f.read()
    if len(data) == 0 or len(data) % UF2_BLOCK_SIZE != 0:
        sys.exit(f"{p}: size {len(data)} is not a multiple of {UF2_BLOCK_SIZE} - not a UF2 file")
    for off in range(0, len(data), UF2_BLOCK_SIZE):
        block = bytearray(data[off:off + UF2_BLOCK_SIZE])
        m0, m1 = struct.unpack_from("<II", block, 0)
        (mend,) = struct.unpack_from("<I", block, UF2_BLOCK_SIZE - 4)
        if m0 != UF2_MAGIC_START0 or m1 != UF2_MAGIC_START1 or mend != UF2_MAGIC_END:
            sys.exit(f"{p}: block at offset {off} has invalid UF2 markers")
        blocks.append(block)

total = len(blocks)
with open(out_path, "wb") as out:
    for i, block in enumerate(blocks):
        struct.pack_into("<II", block, 20, i, total)  # block_no, num_blocks
        out.write(block)
