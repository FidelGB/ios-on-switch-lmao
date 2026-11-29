import struct
import sys
from pathlib import Path

ISLAND_BASE = 0x0020D5E8
ISLAND_MAX = 0x1800


def switch_bt_symbols(elf: bytes) -> dict[str, int]:
    if elf[:6] != b'\x7fELF\x01\x01':
        raise ValueError('expected a little-endian ELF32 payload')
    offset = struct.unpack_from('<I', elf, 32)[0]
    stride, count = struct.unpack_from('<HH', elf, 46)
    if stride != 40:
        raise ValueError('unexpected ELF section layout')
    sections = [struct.unpack_from('<10I', elf, offset + index * stride) for index in range(count)]
    symbols = {}
    for section in sections:
        if section[1] != 2:
            continue
        strings = sections[section[6]]
        names = elf[strings[4] : strings[4] + strings[5]]
        if section[9] != 16:
            raise ValueError('unexpected ELF symbol layout')
        for index in range(section[4], section[4] + section[5], 16):
            name, value, _, _, _, defined = struct.unpack_from('<IIIBBH', elf, index)
            if defined and name < len(names):
                end = names.find(b'\0', name)
                if end < 0:
                    raise ValueError('unterminated ELF symbol')
                symbols[names[name:end].decode()] = value
    return symbols


def switch_bt_header(elf: bytes, binary: bytes) -> str:
    symbols = switch_bt_symbols(elf)
    begin = symbols['switch_bt_island_start']
    bss_start = symbols['switch_bt_bss_start']
    end = symbols['switch_bt_island_end']
    entry = symbols['switch_bt_early_init'] & ~1
    config = symbols['switch_bt_fw_config']

    if begin != ISLAND_BASE:
        raise ValueError(f'unexpected island start {begin:#x}')
    if not 0 < end - begin <= ISLAND_MAX or (end & 3):
        raise ValueError(f'island size {end - begin:#x} exceeds budget {ISLAND_MAX:#x}')
    if config != begin:
        raise ValueError(f'switch_bt_fw_config must sit at island start ({config:#x} != {begin:#x})')
    if not begin < entry < bss_start:
        raise ValueError(f'entry {entry:#x} outside loadable island [{begin:#x}, {bss_start:#x})')
    if not 0 < len(binary) <= bss_start - begin:
        raise ValueError(f'binary size {len(binary):#x} exceeds loadable span {bss_start - begin:#x}')

    lines = [
        '#ifndef SWITCH_BT_FW_PAYLOAD_H',
        '#define SWITCH_BT_FW_PAYLOAD_H',
        '#include <stdint.h>',
        f'static const uint32_t switch_bt_fw_begin = 0x{begin:08x}u;',
        f'static const uint32_t switch_bt_fw_bss_start = 0x{bss_start:08x}u;',
        f'static const uint32_t switch_bt_fw_end = 0x{end:08x}u;',
        f'static const uint32_t switch_bt_fw_entry = 0x{entry:08x}u;',
        f'static const uint32_t switch_bt_fw_config_offset = 0x{config - begin:x}u;',
        'static const uint8_t switch_bt_fw_payload[] = {',
    ]
    lines.extend(
        '    ' + ', '.join(f'0x{value:02x}' for value in binary[offset : offset + 16]) + ','
        for offset in range(0, len(binary), 16)
    )
    lines.extend(['};', '#endif', ''])
    return '\n'.join(lines)


if __name__ == '__main__':
    elf_path, binary_path, header_path = map(Path, sys.argv[1:4])
    header_path.write_text(switch_bt_header(elf_path.read_bytes(), binary_path.read_bytes()))
