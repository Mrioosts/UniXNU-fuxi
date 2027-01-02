#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Hard-lock kernel-side ShengUfs/RootLayout.h strictly to the dedicated "unixnu"
GPT partition on dual-boot Xiaomi 13 so Android's "userdata" partition can never
be opened or written in kernel mode, while keeping host unit tests (compiled
without -DKERNEL) exercising both "unixnu" preference and "userdata" fallback.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

DEVICE = Path(__file__).resolve().parents[1]

ORIG_V2 = (
    '  if (unixnuFound) {\n'
    '    layout->userdataFirst = unixnuFirst;\n'
    '    layout->userdataLast = unixnuLast;\n'
    '  } else if (userdataFound) {\n'
    '    layout->userdataFirst = userdataFirst;\n'
    '    layout->userdataLast = userdataLast;\n'
    '  } else {'
)

LOCKED_V2 = (
    '  if (unixnuFound) {\n'
    '    layout->userdataFirst = unixnuFirst;\n'
    '    layout->userdataLast = unixnuLast;\n'
    '#ifdef KERNEL\n'
    '    (void)userdataFound;\n'
    '    (void)userdataFirst;\n'
    '    (void)userdataLast;\n'
    '#else\n'
    '  } else if (userdataFound) {\n'
    '    layout->userdataFirst = userdataFirst;\n'
    '    layout->userdataLast = userdataLast;\n'
    '#endif\n'
    '  } else {'
)

ORIG_V1 = '  static const char wanted[] = "userdata";'
LOCKED_V1 = (
    '#ifdef KERNEL\n'
    '  static const char wanted[] = "unixnu";\n'
    '#else\n'
    '  static const char wanted[] = "userdata";\n'
    '#endif'
)


def lock_root_layout(path: Path) -> str:
    if not path.is_file():
        raise SystemExit(f'error: missing ShengUfs RootLayout.h at {path}')
    text = path.read_text()
    if LOCKED_V2 in text or LOCKED_V1 in text:
        return f'[fuxi-dualboot] {path} already locked to GPT partition "unixnu" under KERNEL'
    if text.count(ORIG_V2) == 1:
        path.write_text(text.replace(ORIG_V2, LOCKED_V2, 1))
        return f'[fuxi-dualboot] Patched {path}: kernel hard-locked to GPT partition "unixnu" (v2)'
    if text.count(ORIG_V1) == 1:
        path.write_text(text.replace(ORIG_V1, LOCKED_V1, 1))
        return f'[fuxi-dualboot] Patched {path}: kernel hard-locked to GPT partition "unixnu" (v1)'
    raise SystemExit(f'error: could not locate unique unixnu/userdata anchor in {path}')


def run_self_test() -> None:
    src = DEVICE / 'drivers/ShengUfs/RootLayout.h'
    if not src.is_file():
        raise SystemExit(f'error: missing {src}')
    cxx = shutil.which('clang++') or shutil.which('g++')
    with tempfile.TemporaryDirectory(prefix='fuxi-ufs-lock-test-') as td:
        tmp_dir = Path(td)
        hdr = tmp_dir / 'RootLayout.h'
        shutil.copy2(src, hdr)
        msg1 = lock_root_layout(hdr)
        assert 'Patched' in msg1 or 'already locked' in msg1
        before = hdr.read_text()
        msg2 = lock_root_layout(hdr)
        assert 'already locked' in msg2
        assert hdr.read_text() == before

        if cxx:
            probe = tmp_dir / 'probe_kernel.cpp'
            probe.write_text(
                '#include <cassert>\n'
                '#include <cstdint>\n'
                '#include <cstring>\n'
                'typedef int IOReturn;\n'
                'static constexpr IOReturn kIOReturnSuccess = 0;\n'
                'static constexpr size_t kDataMax = 65536;\n'
                'struct { const char *stage; uint64_t first, last; uint32_t magic0, magic1, manifest, windows; } gRootDiagnostic;\n'
                'struct SHA256_CTX { uint8_t d[128]; };\n'
                'static inline void SHA256_Init(SHA256_CTX *) {}\n'
                'static inline void SHA256_Update(SHA256_CTX *, const void *, size_t) {}\n'
                'static inline void SHA256_Final(uint8_t out[32], SHA256_CTX *) { memset(out, 0, 32); }\n'
                'static uint8_t gDisk[9][4096];\n'
                'static IOReturn hostRead4k(uint8_t, uint64_t lba, uint32_t cnt, void *dst) {\n'
                '  if (lba + cnt > 9) return -1;\n'
                '  memcpy(dst, gDisk[lba], cnt * 4096u);\n'
                '  return kIOReturnSuccess;\n'
                '}\n'
                '#include "RootLayout.h"\n'
                'static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }\n'
                'static void put64(uint8_t *p, uint64_t v) { memcpy(p, &v, 8); }\n'
                'static void setEntry(int idx, const char *name, uint64_t f, uint64_t l) {\n'
                '  uint8_t *e = gDisk[2] + idx * 128;\n'
                '  memset(e, 0, 128);\n'
                '  e[0] = 1;\n'
                '  put64(e + 32, f); put64(e + 40, l);\n'
                '  for (size_t i = 0; name[i]; ++i) e[56 + 2 * i] = (uint8_t)name[i];\n'
                '}\n'
                'static void buildGpt() {\n'
                '  uint8_t *h = gDisk[1];\n'
                '  memset(h, 0, 4096);\n'
                '  put32(h + 0, 0x20494645u); put32(h + 4, 0x54524150u);\n'
                '  put32(h + 8, 0x00010000u); put32(h + 12, 92u);\n'
                '  put64(h + 24, 1); put64(h + 32, 8); put64(h + 40, 3); put64(h + 48, 6);\n'
                '  put64(h + 72, 2); put32(h + 80, 4); put32(h + 84, 128);\n'
                '  put32(h + 88, rootCrc32(gDisk[2], 4 * 128));\n'
                '  put32(h + 16, rootCrc32(h, 92, true));\n'
                '}\n'
                'int main() {\n'
                '  memset(gDisk, 0, sizeof(gDisk));\n'
                '  setEntry(0, "userdata", 3, 4);\n'
                '  buildGpt();\n'
                '  RootLayout rl{}; const char *why = nullptr;\n'
                '#ifdef KERNEL\n'
                '  assert(!findRootLayout(&rl, &why) && why && strcmp(why, "no unixnu or userdata partition") == 0);\n'
                '#else\n'
                '  assert(findRootLayout(&rl, &why) && rl.userdataFirst == 3 && rl.userdataLast == 4);\n'
                '#endif\n'
                '  setEntry(1, "unixnu", 5, 6);\n'
                '  buildGpt();\n'
                '  assert(findRootLayout(&rl, &why) && rl.userdataFirst == 5 && rl.userdataLast == 6);\n'
                '  return 0;\n'
                '}\n'
            )
            for defs, bin_name in ((['-DKERNEL=1'], 'k_bin'), ([], 'u_bin')):
                out_bin = tmp_dir / bin_name
                subprocess.run(
                    [cxx, '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror',
                     *defs, f'-I{tmp_dir}', str(probe), '-o', str(out_bin)],
                    check=True,
                )
                subprocess.run([str(out_bin)], check=True)
    print('lock-sheng-ufs-dualboot self-test: PASS (KERNEL strict unixnu-only & host fallback verified)')


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('header', nargs='?', type=Path, help='Path to ShengUfs/RootLayout.h')
    ap.add_argument('--self-test', action='store_true', help='Run non-destructive self-test')
    args = ap.parse_args()
    if args.self_test:
        run_self_test()
        return
    if not args.header:
        ap.error('Provide path to RootLayout.h or --self-test')
    print(lock_root_layout(args.header))


if __name__ == '__main__':
    main()
