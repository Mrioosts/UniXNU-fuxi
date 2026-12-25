#!/usr/bin/env python3
"""Stage signed BlueTool, native bluetoothd, QcaBTType0.dylib, and pinned WCN7850 Bluetooth firmware."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import plistlib
import re
import struct
import subprocess
import sys

DEVICE = Path(__file__).resolve().parents[1]

# Version-locked iOS 27.0.1 (24A446) usr/sbin/bluetoothd patch for standard BT 5.0
# HCI_LE_Extended_Advertising_Report (0x3E/0x0D) primary advertising channel decoding:
# _HCIEventHandler_ExtendedAdvertisingReport (LE_Events.c @ 0x1000b61dc..0x1000b61e8)
# subtracts 0x50 from (legacy_event_type + ((Event_Type >> 8 & 0x3f) << 4)), assuming
# Apple's Broadcom vendor bits 8..13 encode channel {5, 6, 7} -> {0, 1, 2} (Ch 37..39).
# Standard BT 5.0 controllers (WCN7850) leave reserved Event_Type[13:8] == 0, causing
# (0 << 4) - 0x50 = 0xB0 -> high nibble 0xB -> (0xB & 7) + 37 = 40 ("unknown channel"),
# which nearbyd's BtProxMaxOfMeanOfChanFilter / BtProxMedianOfMeanOfChanFilter strictly
# reject (blocking HeadphoneProxService / AirPods pairing popups). NOPing the sub #0x50
# leaves high nibble 0 -> Ch 37, matching Apple's own legacy 0x3E/0x02 report handler.
IOS27_BLUETOOTHD_SHA256 = 'cfd94854d0a2efd3ca4a2de6e55349f43fd0d274a4b8bfa9937f29d9f7208cb1'
IOS27_EXT_ADV_CH_CONTEXT_VA = 0x1000b61dc
IOS27_EXT_ADV_CH_PATCH_VA = 0x1000b61e4
IOS27_EXT_ADV_CH_EXPECTED = (
    0x394177e9,  # ldrb w9, [sp, #0x5d]
    0x0b091108,  # add  w8, w8, w9, lsl #4
    0x51014108,  # sub  w8, w8, #0x50
    0x3900c3e8,  # strb w8, [sp, #0x30]
)
ARM64_NOP = 0xd503201f


def macho_va_to_offset(blob, va):
    if len(blob) < 32 or struct.unpack_from('<I', blob, 0)[0] != 0xfeedfacf:
        raise ValueError('Not a 64-bit Mach-O binary')
    ncmds = struct.unpack_from('<I', blob, 16)[0]
    cursor = 32
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', blob, cursor)
        if cmd == 0x19:  # LC_SEGMENT_64
            vmaddr, vmsize, fileoff, filesize = struct.unpack_from('<4Q', blob, cursor + 24)
            if vmaddr <= va < vmaddr + filesize:
                return fileoff + (va - vmaddr)
        cursor += cmdsize
    raise ValueError(f'VA {va:#x} not found in any Mach-O file-backed segment')


def patch_ios27_ext_adv_channel_bytes(blob):
    data = bytearray(blob)
    ctx_off = macho_va_to_offset(data, IOS27_EXT_ADV_CH_CONTEXT_VA)
    patch_off = macho_va_to_offset(data, IOS27_EXT_ADV_CH_PATCH_VA)
    if patch_off != ctx_off + 8:
        raise ValueError(f'Unexpected offset delta for ext adv channel patch: {ctx_off:#x} vs {patch_off:#x}')
    actual = struct.unpack_from('<4I', data, ctx_off)
    if actual != IOS27_EXT_ADV_CH_EXPECTED:
        raise ValueError(
            f'bluetoothd ext adv channel sequence mismatch at {IOS27_EXT_ADV_CH_CONTEXT_VA:#x}: '
            f'{[hex(w) for w in actual]} != {[hex(w) for w in IOS27_EXT_ADV_CH_EXPECTED]}'
        )
    struct.pack_into('<I', data, patch_off, ARM64_NOP)
    return bytes(data)


def codesign_info(path):
    subprocess.run(['codesign', '--verify', '--strict', str(path)], check=True)
    detail = subprocess.run(
        ['codesign', '--display', '--verbose=4', str(path)],
        check=True, capture_output=True, text=True,
    ).stderr
    cdhash = re.search(r'^CDHash=([0-9a-f]{40})$', detail, re.M)
    identifier = re.search(r'^Identifier=(.+)$', detail, re.M)
    if not cdhash or not identifier:
        raise ValueError(f'Missing code signature identity: {path}')
    ent = subprocess.run(
        ['codesign', '--display', '--entitlements', ':-', str(path)],
        check=True, capture_output=True,
    ).stdout
    return dict(cdhash=cdhash[1], identifier=identifier[1]), plistlib.loads(ent)


def apply_ios27_ext_adv_channel_patch(daemon_path, original_bluetoothd, report, pagesize):
    orig_sig, orig_ent = codesign_info(original_bluetoothd)
    patched = patch_ios27_ext_adv_channel_bytes(daemon_path.read_bytes())
    daemon_path.write_bytes(patched)
    daemon_path.chmod(0o755)
    subprocess.run(
        ['codesign', '--force', '--sign', '-', '--pagesize', str(pagesize),
         '--preserve-metadata=identifier,entitlements,flags', str(daemon_path)],
        check=True,
    )
    new_sig, new_ent = codesign_info(daemon_path)
    if new_ent != orig_ent or new_sig['identifier'] != orig_sig['identifier']:
        raise ValueError('Re-signed bluetoothd entitlements or identifier changed')
    final_bytes = daemon_path.read_bytes()
    report['files']['bin/bluetoothd'] = dict(
        new_sig,
        sha256=hashlib.sha256(final_bytes).hexdigest(),
        bytes=len(final_bytes),
    )
    patch_meta = report.setdefault('patch', {})
    patch_meta.setdefault('patches', []).append(dict(
        address=hex(IOS27_EXT_ADV_CH_PATCH_VA),
        original=[hex(IOS27_EXT_ADV_CH_EXPECTED[2])],
        patched=[hex(ARM64_NOP)],
        note='standard BT 5.0 0x3E/0x0D extended adv report default channel 37 (avoid unknown Ch 40)',
    ))
    print(f'Patched bluetoothd ext-adv primary channel at {IOS27_EXT_ADV_CH_PATCH_VA:#x} '
          f'(0x51014108 -> nop, pagesize={pagesize})')


def find_qca_bluetooth(explicit, unixnu):
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if (p / 'include/qbt.h').is_file():
            return p
        raise SystemExit(f'QcaBluetooth missing include/qbt.h: {p}')
    candidates = []
    if os.environ.get('QCA_BLUETOOTH_DIR'):
        candidates.append(Path(os.environ['QCA_BLUETOOTH_DIR']))
    candidates.append(DEVICE / 'drivers/QcaBluetooth')
    candidates.append(unixnu / 'drivers/QcaBluetooth')
    feeds = unixnu / 'out/feeds'
    if feeds.is_dir():
        candidates.extend(sorted(feeds.glob('QcaBluetooth-*')))
    for c in candidates:
        if (c / 'include/qbt.h').is_file():
            return c.resolve()
    raise SystemExit('Cannot locate QcaBluetooth component checkout; pass --component or run unixnu fetch')


def main():
    default_pagesize = int(os.environ.get('UNIXNU_PAGE_SIZE') or '16384')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('target', choices=('ios27', 'macos27'))
    parser.add_argument('--unixnu', type=Path, default=DEVICE.parent / 'UniXNU')
    parser.add_argument('--os-root', type=Path, default=None, help='Mounted OS root containing usr/sbin/bluetoothd')
    parser.add_argument('--bluetoothd', type=Path, default=None, help='Direct path to original usr/sbin/bluetoothd')
    parser.add_argument('--component', type=Path, default=None, help='Path to resolved QcaBluetooth checkout')
    parser.add_argument('--firmware-source', type=Path, default=DEVICE / '.cache/firmware/qca')
    parser.add_argument('--pagesize', type=int, default=default_pagesize, choices=(4096, 16384),
                        help='Code-signature page size in bytes (default: UNIXNU_PAGE_SIZE or 16384)')
    args = parser.parse_args()

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').unlink(missing_ok=True)

    unixnu = args.unixnu.expanduser().resolve()
    component = find_qca_bluetooth(args.component, unixnu)

    bluetoothd = args.bluetoothd
    if bluetoothd is None:
        if args.os_root is None:
            parser.error('Pass either --bluetoothd or --os-root')
        bluetoothd = args.os_root / 'usr/sbin/bluetoothd'
    bluetoothd = bluetoothd.expanduser().resolve()
    if not bluetoothd.is_file():
        raise SystemExit(f'Missing original bluetoothd: {bluetoothd}')

    bt_bytes = bluetoothd.read_bytes()
    bt_sha = hashlib.sha256(bt_bytes).hexdigest()
    print(f'Original bluetoothd: {bluetoothd} ({len(bt_bytes)} bytes, sha256={bt_sha})')

    userland = out / 'userland'
    subprocess.run(
        [sys.executable, str(component / 'tools/build-userland.py'), str(userland),
         '--bluetoothd', str(bluetoothd), '--os', args.target, '--pagesize', str(args.pagesize)],
        check=True,
    )
    subprocess.run(
        [sys.executable, str(DEVICE / 'scripts/stage-bluetooth-firmware.py'), str(out),
         '--source', str(args.firmware_source), '--fetch'],
        check=True,
    )

    firmware = json.loads((out / 'bluetooth-firmware.json').read_text())
    report = json.loads((userland / 'report.json').read_text())
    if args.target == 'ios27':
        if bt_sha != IOS27_BLUETOOTHD_SHA256:
            raise SystemExit(
                f'Unexpected iOS 27 bluetoothd sha256={bt_sha} (expected {IOS27_BLUETOOTHD_SHA256})'
            )
        apply_ios27_ext_adv_channel_patch(userland / 'bin/bluetoothd', bluetoothd, report, args.pagesize)
        (userland / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    names = ('sbin', 'lib') if args.target == 'macos27' else ('bluetooth-bin', 'bluetooth-lib')
    report['directories'] = {
        names[0]: 'userland/bin',
        names[1]: 'userland/lib',
        firmware['firmware_prefix']: firmware['firmware_prefix'],
    }
    report['firmware'] = firmware
    marker = {
        'native_input_sha256': report['native_input_sha256'],
        'files': {name: item['sha256'] for name, item in report['files'].items()},
    }
    marker_path = userland / 'bin/QcaBluetooth.runtime'
    marker_path.write_text(json.dumps(marker, sort_keys=True) + '\n')
    report['runtime_marker_sha256'] = hashlib.sha256(marker_path.read_bytes()).hexdigest()
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'Staged Bluetooth runtime: {out}')


if __name__ == '__main__':
    main()
