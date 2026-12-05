import copy
import plistlib
import shutil
import stat
import struct
import subprocess
from pathlib import Path

from tools.common import macho
from tools.install_policy.installd import arm64_slice


def sign_file(path: Path, identifier: str | None = None, entitlements: Path | None = None) -> None:
    args = [
        '/usr/bin/codesign',
        '--force',
        '--sign',
        '-',
        '--timestamp=none',
        '--pagesize',
        '4096',
        '--preserve-metadata='
        + ('entitlements,flags,runtime' if identifier else 'identifier,entitlements,flags,runtime'),
        '--generate-entitlement-der',
    ]
    if identifier:
        args += ['--identifier', identifier]
    if entitlements:
        args += ['--entitlements', str(entitlements)]
    try:
        subprocess.run([*args, str(path)], check=True, capture_output=True)
    except subprocess.CalledProcessError as exc:
        def output_text(value: bytes | str | None) -> str:
            if value is None:
                return ''
            if isinstance(value, bytes):
                return value.decode('utf-8', errors='replace').strip()
            return value.strip()

        stdout = output_text(exc.stdout)
        stderr = output_text(exc.stderr)
        raise RuntimeError(
            f'codesign failed for {path} (exit {exc.returncode})\n'
            f'stdout:\n{stdout or "<empty>"}\n'
            f'stderr:\n{stderr or "<empty>"}'
        ) from exc


def materialize_bundle_file(path: Path) -> None:
    """Replace a bundle-critical symlink with a regular copy of its target."""
    if path.is_symlink():
        target = path.resolve(strict=True)
        target_mode = target.stat().st_mode
        if not stat.S_ISREG(target_mode):
            raise ValueError(f'bundle-critical path does not resolve to a regular file: {path}')
        data = target.read_bytes()
        path.unlink()
        path.write_bytes(data)
        path.chmod(stat.S_IMODE(target_mode))
    if not path.is_file() or not stat.S_ISREG(path.stat().st_mode):
        raise ValueError(f'bundle-critical path is not a regular file: {path}')


def describe_bundle_symlinks(root: Path) -> str:
    """Describe bundle symlinks without following or modifying the bundle tree."""
    root = root.resolve()
    links = []
    for path in sorted(root.rglob('*')):
        if not path.is_symlink():
            continue
        link_target = path.readlink()
        try:
            resolved = (path.parent / link_target).resolve(strict=False)
            exists = resolved.exists()
            try:
                resolved.relative_to(root)
                within_bundle = True
            except ValueError:
                within_bundle = False
            kind = 'directory' if resolved.is_dir() else 'file' if resolved.is_file() else 'other'
            links.append(
                f'{path.relative_to(root)} -> {link_target} | resolved={resolved} | '
                f'exists={exists} | within_bundle={within_bundle} | type={kind}'
            )
        except (OSError, RuntimeError) as error:
            links.append(
                f'{path.relative_to(root)} -> {link_target} | resolution_error={type(error).__name__}: {error}'
            )
    if not links:
        return 'No symbolic links found in bundle.'
    return f'Symbolic links in bundle ({len(links)}):\\n' + '\\n'.join(links)

def sign_bundle(source: Path, destination: Path, entitlements: Path) -> Path:
    shutil.copytree(source, destination, symlinks=True)
    for path in [destination, *destination.rglob('*')]:
        if not path.is_symlink():
            path.chmod(path.stat().st_mode | 0o200)
    images = []
    for path in destination.rglob('*'):
        if path.is_symlink() or not path.is_file():
            continue
        data = path.read_bytes()
        if data[:4] in (b'\xcf\xfa\xed\xfe', b'\xca\xfe\xba\xbe'):
            path.write_bytes(arm64_slice(data))
            sign_file(path)
            images.append(path)
    bundles = [
        destination,
        *[p for p in destination.rglob('*') if p.suffix in ('.app', '.appex', '.framework', '.xpc')],
    ]
    for bundle in sorted(bundles, key=lambda p: len(p.parts), reverse=True):
        info_path = bundle / 'Info.plist'
        materialize_bundle_file(info_path)
        info = plistlib.loads(info_path.read_bytes())
        executable = bundle / info['CFBundleExecutable']
        materialize_bundle_file(executable)
        sign_file(bundle, info['CFBundleIdentifier'], entitlements if bundle == destination else None)
    for path in images:
        data = path.read_bytes()
        check_signature(data, macho.macho(data))
    info = plistlib.loads((destination / 'Info.plist').read_bytes())
    data = (destination / info['CFBundleExecutable']).read_bytes()
    check_signature(data, macho.macho(data), info['CFBundleIdentifier'])
    try:
        subprocess.run(
            ['/usr/bin/codesign', '--verify', '--deep', '--strict', str(destination)],
            check=True,
            capture_output=True,
        )
    except subprocess.CalledProcessError as exc:
        def output_text(value: bytes | str | None) -> str:
            if value is None:
                return ''
            if isinstance(value, bytes):
                return value.decode('utf-8', errors='replace').strip()
            return value.strip()

        stdout = output_text(exc.stdout)
        stderr = output_text(exc.stderr)
        verbose = subprocess.run(
            ['/usr/bin/codesign', '--verify', '--deep', '--strict', '--verbose=4', str(destination)],
            check=False,
            capture_output=True,
            text=True,
        )
        verbose_output = '\\n'.join(
            part.strip() for part in (verbose.stdout, verbose.stderr) if part and part.strip()
        )
        symlinks = describe_bundle_symlinks(destination)
        raise RuntimeError(
            f'codesign verification failed for {destination} (exit {exc.returncode})\\n'
            f'stdout:\\n{stdout or "<empty>"}\\n'
            f'stderr:\\n{stderr or "<empty>"}\\n'
            f'verbose verification (exit {verbose.returncode}):\\n{verbose_output or "<empty>"}\\n'
            f'{symlinks}'
        ) from exc
    return destination


def sign(entries: dict, work: Path) -> None:
    target = work / 'image'
    for name, (member, data) in list(entries.items()):
        if not member.isfile() or data[:4] not in (b'\xcf\xfa\xed\xfe', b'\xca\xfe\xba\xbe'):
            continue
        thin = arm64_slice(data)
        macho.macho(thin)
        target.write_bytes(thin)
        sign_file(target)
        subprocess.run(['/usr/bin/codesign', '--verify', '--strict', str(target)], check=True, capture_output=True)
        updated = target.read_bytes()
        image = macho.macho(updated)
        check_signature(updated, image)
        signed_member = copy.copy(member)
        signed_member.size = len(updated)
        entries[name] = signed_member, updated


def check_signature(data: bytes, image: dict, expected_identifier: str | None = None) -> None:
    commands = [offset for command, offset, _ in image['commands'] if command == macho.LC_CODE_SIGNATURE]
    if len(commands) != 1:
        raise ValueError('signed bootstrap image lacks one code signature')
    offset, length = struct.unpack_from('<II', data, commands[0] + 8)
    if offset + length > len(data) or length < 12:
        raise ValueError('code signature is outside the image')
    blob = data[offset : offset + length]
    magic, size, count = struct.unpack_from('>III', blob)
    if magic != 0xFADE0CC0 or size > len(blob) or 12 + 8 * count > size:
        raise ValueError('invalid signature superblob')
    slots, sha256 = set(), False
    for index in range(count):
        slot, start = struct.unpack_from('>II', blob, 12 + 8 * index)
        slots.add(slot)
        if start + 8 > size:
            raise ValueError('invalid signature slot')
        kind, extent = struct.unpack_from('>II', blob, start)
        if extent < 8 or start + extent > size:
            raise ValueError('invalid signature slot extent')
        if kind == 0xFADE0C02:
            if extent < 40 or blob[start + 39] != 12 or struct.unpack_from('>I', blob, start + 28)[0] == 0:
                raise ValueError('bootstrap CodeDirectory requires 4K code pages')
            sha256 |= blob[start + 37] in (2, 3)
            check_identifier(blob, start, extent, expected_identifier)
    if not sha256 or (5 in slots and 7 not in slots):
        raise ValueError('bootstrap signature requires SHA256 and DER entitlements')


def check_identifier(blob: bytes, start: int, extent: int, expected: str | None) -> None:
    if expected is None:
        return
    identifier = struct.unpack_from('>I', blob, start + 20)[0]
    if not 40 <= identifier < extent:
        raise ValueError('bootstrap CodeDirectory identifier offset is invalid')
    raw = blob[start + identifier : start + extent]
    if raw.split(b'\0', 1)[0] != expected.encode():
        raise ValueError('bootstrap CodeDirectory has the wrong privileged executable identity')
