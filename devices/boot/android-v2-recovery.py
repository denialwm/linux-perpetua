#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Pack a signed Android v2 recovery with an embedded recovery DTBO.

TEMPLATE is a working, full recovery image signed by KEY. IMAGE is an arm64
Image with the built-in device tree. Keep the template's board data, command
line, load addresses, AVB salt, rollback counters and properties. Reject
unrecognised layouts rather than dropping another payload. Needs avbtool
and unpack_bootimg. Never accesses a device or overwrites an image.
"""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import tempfile


def check(ok, message):
    if not ok:
        raise SystemExit(message)


def run(tool, *args):
    result = subprocess.run([tool, *map(str, args)], capture_output=True)
    check(result.returncode == 0, f'{tool} {args[0]} failed')
    return result.stdout


def aligned(size, page):
    return size + (-size % page)


def metadata(path, key):
    info = run('avbtool', 'info_image', '--image', path).decode()

    def field(name):
        matches = re.findall(r'^[ \t]*' + name + r':[ \t]+(\S+)', info, re.M)
        check(len(matches) == 1, 'missing or ambiguous AVB field: ' + name)
        return matches[0]

    check(field('Partition Name') == 'recovery', 'expected a recovery hash')
    check(field('Hash Algorithm') == 'sha256', 'unsupported hash algorithm')
    algorithm = field('Algorithm')
    check(algorithm.startswith('SHA256_RSA'), 'expected a signed recovery')
    check(re.findall(r'^[ \t]*Flags:[ \t]+(\S+)', info, re.M) == ['0', '0'],
          'unsupported AVB flags')
    descriptors = info.partition('Descriptors:\n')[2].splitlines()
    check(descriptors.count('    Hash descriptor:') == 1, 'expected one hash descriptor')
    props = []
    for line in descriptors:
        if line.startswith('      ') or line == '    Hash descriptor:':
            continue
        prop = re.fullmatch(r"    Prop: ([\w.-]+) -> '([^'\\]*)'", line)
        check(prop, 'unsupported AVB descriptor')
        props += ['--prop', prop[1] + ':' + prop[2]]

    run('avbtool', 'verify_image', '--image', path, '--key', key)
    args = ['--algorithm', algorithm, '--salt', field('Salt'),
            '--rollback_index', field('Rollback Index'),
            '--rollback_index_location', field('Rollback Index Location')]
    return int(field('Original image size')), args + props


def arm64(image):
    check(image[56:60] == b'ARM\x64', 'expected a raw arm64 Image')
    return struct.unpack_from('<QQ', image, 8)


def pack(stock, size, image, ramdisk):
    check(len(stock) >= 1660 and stock[:8] == b'ANDROID!', 'invalid boot header')
    (ks, ka, rs, ra, second, _, _, page, version) = struct.unpack_from('<9I', stock, 8)
    ds, offset, header, ts, ta = struct.unpack_from('<IQIIQ', stock, 1632)
    check(version == 2 and header == 1660 and not second, 'expected a v2 recovery')
    check(page in (2048, 4096, 8192, 16384), 'unexpected page size')
    check(ks and rs and ds and ts, 'missing kernel, ramdisk, recovery DTBO or DTB')
    check(offset == page + aligned(ks, page) + aligned(rs, page), 'invalid DTBO offset')
    table = offset + aligned(ds, page)
    check(table + aligned(ts, page) == size <= len(stock), 'unsupported recovery tail')
    overlay, dtb = stock[offset:offset + ds], stock[table:table + ts]
    check(stock[page:page + 2] == b'\x1f\x8b', 'expected a gzip kernel')
    old_offset, _ = arm64(gzip.decompress(stock[page:page + ks]))
    text_offset, footprint = arm64(image)
    check(text_offset == old_offset, 'kernel text offset differs from the template')
    check(footprint and ka + max(footprint, len(image)) <= ra, 'kernel overlaps ramdisk')
    check(ramdisk and ra + len(ramdisk) <= ta, 'empty or overlapping ramdisk')

    kernel = gzip.compress(image, compresslevel=9, mtime=0)
    result = bytearray(stock[:page])
    struct.pack_into('<I', result, 8, len(kernel))
    struct.pack_into('<I', result, 16, len(ramdisk))
    new_offset = page + aligned(len(kernel), page) + aligned(len(ramdisk), page)
    struct.pack_into('<Q', result, 1636, new_offset)
    # The v2 identifier includes the size of the empty second stage.
    digest = hashlib.sha1()
    for data in (kernel, ramdisk, b'', overlay, dtb):
        digest.update(data)
        digest.update(struct.pack('<I', len(data)))
        result.extend(data)
        result.extend(bytes(-len(data) % page))
    result[576:608] = digest.digest().ljust(32, b'\0')
    check(len(result) < len(stock), 'recovery partition too small')
    return result, dict(kernel=kernel, ramdisk=ramdisk, recovery_dtbo=overlay, dtb=dtb)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('template', 'image', 'ramdisk', 'key', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('evidence', type=Path, nargs='?')
    args = parser.parse_args()
    check(not os.path.lexists(args.output), 'output already exists')
    for item in (args.template, args.image, args.ramdisk, args.key):
        check(item.is_file(), 'all inputs must be regular files')
    stock = args.template.read_bytes()
    image = args.image.read_bytes()
    ramdisk = args.ramdisk.read_bytes()
    with tempfile.TemporaryDirectory(dir=args.output.parent) as work:
        # avbtool resolves the partition name next to the image it verifies.
        path = Path(work) / 'recovery.img'
        path.touch(mode=0o600)
        path.write_bytes(stock)
        size, params = metadata(path, args.key)
        body, sections = pack(stock, size, image, ramdisk)
        path.write_bytes(body)
        run('avbtool', 'add_hash_footer', '--image', path, '--partition_size', len(stock),
            '--partition_name', 'recovery', '--hash_algorithm', 'sha256',
            '--key', args.key, *params)
        check(metadata(path, args.key) == (len(body), params), 'AVB metadata changed')
        result = path.read_bytes()
        check(len(result) == len(stock) and result.startswith(body), 'recovery layout changed')
        unpacked = Path(work) / 'unpacked'
        run('unpack_bootimg', '--boot_img', path, '--out', unpacked)
        for name, data in sections.items():
            check((unpacked / name).read_bytes() == data, 'unpacked ' + name + ' differs')
        check(gzip.decompress(sections['kernel']) == image, 'Image changed')
        record = {'bytes': len(result), 'sha256': hashlib.sha256(result).hexdigest(),
                  'template_sha256': hashlib.sha256(stock).hexdigest(),
                  'image_sha256': hashlib.sha256(image).hexdigest()}
        if args.evidence:
            args.evidence.mkdir(parents=True, exist_ok=True)
            with (args.evidence / 'recovery-format.json').open('x') as out:
                json.dump(record, out, indent=2)
                out.write('\n')
        os.link(path, args.output)
    print(json.dumps(record))


if __name__ == '__main__':
    main()
