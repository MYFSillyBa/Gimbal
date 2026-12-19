"""Compile real control sources against only host HAL/RTOS services.

Run: python tests/test_gimbal_control.py --cc <host-gcc> [--case imu]
"""
import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def function(path, name):
    """Compile the unchanged production IRQ body without unrelated MCU ISRs."""
    source = path.read_text(encoding='utf-8')
    match = re.search(r'^void\s+' + re.escape(name) + r'\([^;{}]*\)\s*\{', source, re.M)
    if not match:
        raise RuntimeError(f'Missing IRQ {name}')
    depth, end = 1, match.end()
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cc', required=True)
    parser.add_argument('--case', action='append')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='gimbal-regression-') as tmp:
        out = Path(tmp)
        (out / 'main.h').write_text('#include <stddef.h>\n#include "host_uart.h"\n', encoding='utf-8')
        (out / 'FreeRTOS.h').write_text('#include <stdint.h>\ntypedef uint32_t TickType_t;\n#define pdMS_TO_TICKS(x) (x)\n#define taskENTER_CRITICAL() ((void)0)\n#define taskEXIT_CRITICAL() ((void)0)\n', encoding='utf-8')
        (out / 'task.h').write_text('TickType_t xTaskGetTickCount(void);\nvoid vTaskDelayUntil(TickType_t *, TickType_t);\n', encoding='utf-8')
        (out / 'cmsis_os2.h').write_text('void osDelay(unsigned);\n', encoding='utf-8')
        (out / 'irq_under_test.h').write_text(
            function(ROOT / 'Core/Src/stm32h7xx_it.c', 'USART2_IRQHandler') +
            function(ROOT / 'Core/Src/stm32h7xx_it.c', 'DMA1_Stream6_IRQHandler'), encoding='utf-8')
        result = 0
        for name in (args.case or ['imu', 'shooter', 'control', 'gimbal', 'fold', 'can', 'uart']):
            source = ROOT / f'tests/test_{name}.c'
            exe = out / f'{name}.exe'
            command = [args.cc, '-std=c11', '-Wall', '-Wextra', '-Werror',
                       '-Wno-unused-parameter', '-Wno-unused-function',
                       '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections']
            if name == 'uart':
                command += ['-Wno-pointer-to-int-cast', '-Wno-int-to-pointer-cast']
            for directory in [out, ROOT / 'tests/stubs', ROOT / 'BSP', ROOT / 'APP', ROOT / 'Task']:
                command += ['-I', str(directory)]
            subprocess.run(command + [str(source), '-o', str(exe), '-lm'], check=True)
            result |= subprocess.run([str(exe)], check=False).returncode
        raise SystemExit(result)


if __name__ == '__main__':
    main()
