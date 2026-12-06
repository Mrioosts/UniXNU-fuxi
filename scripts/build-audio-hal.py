#!/usr/bin/env python3
"""Build and 4 KiB-page ad-hoc sign the CoreAudio AudioServerPlugIn bundle (ShengAudio.driver).

Staged into gpuaddon.bin under audio/ShengAudio.driver/ so patches/xnu/fuxi-audio-hal-mount.patch
overlays it at /System/Library/Audio/Plug-Ins/HAL/ShengAudio.driver for audiomxd.
"""
import argparse
import json
import plistlib
import re
import shutil
import subprocess
from pathlib import Path


FACTORY_UUID = '5348454E-4741-5544-494F-000000000001'
PLUGIN_TYPE_UUID = '443ABAB8-E7B3-491A-B985-BEB9187030DB'
BUNDLE_ID = 'org.unixnu.ShengAudio'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path, help='Directory where ShengAudio.driver and report.json are written')
    parser.add_argument('target', choices=('ios27', 'ios', 'macos27'), default='ios27', nargs='?')
    args = parser.parse_args()

    device = Path(__file__).resolve().parents[1]
    out_dir = args.output_dir.expanduser().resolve()
    macos = args.target == 'macos27'
    ios27 = args.target in ('ios27', 'macos27')

    bundle = out_dir / 'ShengAudio.driver'
    if bundle.exists():
        shutil.rmtree(bundle)
    contents = bundle / 'Contents' if macos else bundle
    code_dir = contents / 'MacOS' if macos else bundle
    code_dir.mkdir(parents=True, exist_ok=True)

    sdk = subprocess.check_output(
        ['xcrun', '--sdk', 'macosx' if macos else 'iphoneos', '--show-sdk-path'],
        text=True,
    ).strip()
    triple = {
        'ios': 'arm64-apple-ios17.0',
        'ios27': 'arm64e-apple-ios27.0',
        'macos27': 'arm64e-apple-macos27.0',
    }[args.target]

    src = device / 'hal/ShengAudioPlugIn.c'
    exe = code_dir / 'ShengAudio'
    subprocess.run([
        'xcrun', 'clang',
        '-target', triple,
        '-isysroot', sdk,
        '-std=c11',
        '-O2',
        '-g0',
        '-fvisibility=hidden',
        '-Wall', '-Wextra', '-Werror',
        '-fstack-protector-strong',
        '-bundle',
        '-I', str(device / 'package'),
        '-I', str(device / 'hal'),
        str(src),
        '-framework', 'CoreFoundation',
        '-lm',
        '-o', str(exe),
    ], check=True)
    for dsym in bundle.rglob('*.dSYM'):
        if dsym.is_dir():
            shutil.rmtree(dsym)
    subprocess.run(['strip', '-x', str(exe)], check=True)

    exports = subprocess.check_output(['nm', '-gU', str(exe)], text=True)
    if ' _ShengAudioPlugIn_Create' not in exports:
        raise SystemExit(f'Missing exported _ShengAudioPlugIn_Create symbol in {exe}')

    header = exe.read_bytes()[:16]
    magic = int.from_bytes(header[0:4], 'little')
    cputype = int.from_bytes(header[4:8], 'little')
    subtype = int.from_bytes(header[8:12], 'little') & 0xffffff
    want_subtype = 2 if ios27 else 0
    if (magic, cputype, subtype) != (0xfeedfacf, 0x100000c, want_subtype):
        raise SystemExit(f'Unexpected Mach-O header for {args.target}: {(hex(magic), hex(cputype), subtype)}')

    info_plist = {
        'CFBundleDevelopmentRegion': 'en',
        'CFBundleExecutable': 'ShengAudio',
        'CFBundleIdentifier': BUNDLE_ID,
        'CFBundleInfoDictionaryVersion': '6.0',
        'CFBundleName': 'ShengAudio',
        'CFBundlePackageType': 'BNDL',
        'CFBundleShortVersionString': '1.0',
        'CFBundleSupportedPlatforms': ['MacOSX'] if macos else ['iPhoneOS'],
        'CFBundleVersion': '1',
        'CFPlugInFactories': {FACTORY_UUID: 'ShengAudioPlugIn_Create'},
        'CFPlugInTypes': {PLUGIN_TYPE_UUID: [FACTORY_UUID]},
        **({'LSMinimumSystemVersion': '27.0'} if macos else {'MinimumOSVersion': '17.0'}),
    }
    (contents / 'Info.plist').write_bytes(plistlib.dumps(info_plist, fmt=plistlib.FMT_XML))

    subprocess.run([
        'codesign', '--force', '--sign', '-', '--pagesize', '4096',
        '--identifier', BUNDLE_ID, str(bundle),
    ], check=True)
    machos = [
        p for p in bundle.rglob('*')
        if p.is_file() and p.read_bytes()[:4] in (b'\xcf\xfa\xed\xfe', b'\xca\xfe\xba\xbe')
    ]
    if machos != [exe]:
        raise SystemExit(f'Unexpected Mach-O files in {bundle}: {[str(p) for p in machos]}')
    subprocess.run(['codesign', '--verify', '--strict', str(bundle)], check=True)
    subprocess.run(['codesign', '--verify', '--strict', str(exe)], check=True)
    detail = subprocess.run(
        ['codesign', '--display', '--verbose=4', str(bundle)],
        check=True, capture_output=True, text=True,
    ).stderr
    match = re.search(r'^CDHash=([a-f0-9]{40})$', detail, re.M)
    if not match or not re.search(r'^Page size=4096$', detail, re.M):
        raise SystemExit(f'Unexpected codesign output for {bundle}:\n{detail}')
    cdhash = match[1]

    report = {
        'target': args.target,
        'bundle': 'ShengAudio.driver',
        'identifier': BUNDLE_ID,
        'executable_bytes': exe.stat().st_size,
        'cdhash': cdhash,
    }
    (out_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'PASS: ShengAudio.driver built and 4K-signed ({exe.stat().st_size} bytes, CDHash {cdhash})')


if __name__ == '__main__':
    main()
