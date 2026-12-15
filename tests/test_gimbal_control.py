"""Compile real control sources against only host HAL/RTOS services.

Run: python tests/test_gimbal_control.py --cc <host-gcc> [--case imu]
List cases: python tests/test_gimbal_control.py --list
"""
import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / 'tests'
DEFAULT_CASES = ('imu', 'shooter', 'control', 'gimbal', 'fold', 'can', 'uart')
HOST_HEADERS = {
    'main.h': '#include <stddef.h>\n#include "host_uart.h"\n',
    'FreeRTOS.h': (
        '#include <stdint.h>\n'
        'typedef uint32_t TickType_t;\n'
        '#define pdMS_TO_TICKS(x) (x)\n'
        '#define taskENTER_CRITICAL() ((void)0)\n'
        '#define taskEXIT_CRITICAL() ((void)0)\n'
    ),
    'task.h': (
        'TickType_t xTaskGetTickCount(void);\n'
        'void vTaskDelayUntil(TickType_t *, TickType_t);\n'
    ),
    'cmsis_os2.h': 'void osDelay(unsigned);\n',
}


def read_irq_body(source, name):
    """Compile the unchanged production IRQ body without unrelated MCU ISRs."""
    match = re.search(r'^void\s+' + re.escape(name) + r'\([^;{}]*\)\s*\{', source, re.M)
    if not match:
        raise RuntimeError(f'Missing IRQ {name}')
    depth, end = 1, match.end()
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


def prepare_host_headers(out, cases):
    for filename, contents in HOST_HEADERS.items():
        (out / filename).write_text(contents, encoding='utf-8')

    if 'uart' in cases:
        source = (ROOT / 'Core/Src/stm32h7xx_it.c').read_text(encoding='utf-8')
        (out / 'irq_under_test.h').write_text(
            read_irq_body(source, 'USART2_IRQHandler')
            + read_irq_body(source, 'DMA1_Stream6_IRQHandler'),
            encoding='utf-8',
        )


def compile_and_run(cc, cases, sources, out):
    command = [cc, '-std=c11', '-Wall', '-Wextra', '-Werror',
               '-Wno-unused-parameter', '-Wno-unused-function',
               '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections']
    for directory in (out, TESTS / 'stubs', ROOT / 'BSP', ROOT / 'APP', ROOT / 'Task'):
        command += ['-I', str(directory)]

    result = 0
    for name in cases:
        exe = out / f'{name}.exe'
        extra_flags = ['-Wno-pointer-to-int-cast', '-Wno-int-to-pointer-cast'] if name == 'uart' else []
        subprocess.run(
            command + extra_flags + [str(sources[name]), '-o', str(exe), '-lm'],
            check=True,
        )
        result |= subprocess.run([str(exe)], check=False).returncode
    return result


def main():
    sources = {path.stem[len('test_'):]: path for path in sorted(TESTS.glob('test_*.c'))}
    parser = argparse.ArgumentParser()
    parser.add_argument('--cc', help='Host C compiler')
    parser.add_argument('--case', action='append', choices=sources, help='Run only the named case')
    parser.add_argument('--list', action='store_true', help='List default and optional cases')
    args = parser.parse_args()

    if args.list:
        for name in sources:
            group = 'default' if name in DEFAULT_CASES else 'optional'
            print(f'{name:<18} {group}')
        return 0

    if args.cc is None:
        parser.error('--cc is required to run tests')

    cases = args.case or DEFAULT_CASES
    with tempfile.TemporaryDirectory(prefix='gimbal-regression-') as tmp:
        out = Path(tmp)
        prepare_host_headers(out, cases)
        return compile_and_run(args.cc, cases, sources, out)


if __name__ == '__main__':
    raise SystemExit(main())
