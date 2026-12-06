#!/usr/bin/env python3
"""Range-only preflight for the iPad12,1 iPadOS restore IPSW.

This checks the ZIP central directory and BuildManifest.plist without downloading
the multi-gigabyte OS, cryptex, or kernelcache members. It does not pin members,
decrypt AEA files, or build an image.
"""

from __future__ import annotations

import argparse
import json
import plistlib
import struct
import urllib.error
import urllib.request
import zlib

CHUNK = 8 << 20
XNU_REPOSITORY = "apple-oss-distributions/xnu"


class RemoteZip:
    def __init__(self, url: str) -> None:
        self.url = url
        request = urllib.request.Request(url, method="HEAD", headers={"User-Agent": "ios-on-switch-lmao-preflight"})
        with urllib.request.urlopen(request, timeout=60) as response:
            self.size = int(response.headers.get("Content-Length", "0"))
            self.accept_ranges = response.headers.get("Accept-Ranges", "").lower()

        if self.size <= 0:
            raise RuntimeError("The IPSW server did not provide a valid Content-Length.")

    def read(self, start: int, end: int) -> bytes:
        request = urllib.request.Request(
            self.url,
            headers={
                "Range": f"bytes={start}-{end - 1}",
                "User-Agent": "ios-on-switch-lmao-preflight",
            },
        )
        with urllib.request.urlopen(request, timeout=120) as response:
            if response.status != 206:
                raise RuntimeError(
                    f"Server ignored HTTP Range (status {response.status}); refusing a full IPSW download."
                )
            data = response.read()
            expected = end - start
            if len(data) != expected:
                raise RuntimeError(f"Short range response: expected {expected} bytes, received {len(data)}.")
            return data

    def members(self) -> dict[str, dict[str, int]]:
        tail_start = max(0, self.size - 65536 - 22)
        tail = self.read(tail_start, self.size)
        eocd = tail.rfind(b"PK\x05\x06")
        if eocd < 0:
            raise RuntimeError("ZIP end-of-central-directory record not found.")

        _, _, _, _, _, cd_size, cd_offset, comment_len = struct.unpack_from("<4H2IH", tail, eocd + 4)
        if cd_offset == 0xFFFFFFFF or cd_size == 0xFFFFFFFF:
            zip64 = tail.rfind(b"PK\x06\x06")
            if zip64 < 0:
                raise RuntimeError("ZIP64 locator found no ZIP64 end-of-central-directory record.")
            _, _, _, _, _, _, _, _, cd_size, cd_offset = struct.unpack_from("<4sQ2H2I4Q", tail, zip64)

        data = self.read(cd_offset, cd_offset + cd_size)
        members: dict[str, dict[str, int]] = {}
        at = 0
        while at + 46 <= len(data) and data[at : at + 4] == b"PK\x01\x02":
            method, crc, csize, usize, name_len, extra_len, comment_len = struct.unpack_from(
                "<H4xIIIHHH", data, at + 10
            )
            local_header = struct.unpack_from("<I", data, at + 42)[0]
            name_start = at + 46
            name = data[name_start : name_start + name_len].decode("utf-8")
            extra = data[name_start + name_len : name_start + name_len + extra_len]
            cursor = 0
            while cursor + 4 <= len(extra):
                tag, length = struct.unpack_from("<HH", extra, cursor)
                payload = extra[cursor + 4 : cursor + 4 + length]
                if tag == 1:
                    values = list(struct.unpack_from("<" + "Q" * (len(payload) // 8), payload))
                    if usize == 0xFFFFFFFF:
                        usize = values.pop(0)
                    if csize == 0xFFFFFFFF:
                        csize = values.pop(0)
                    if local_header == 0xFFFFFFFF:
                        local_header = values.pop(0)
                cursor += 4 + length
            members[name] = {
                "method": method,
                "crc32": crc,
                "csize": csize,
                "size": usize,
                "header": local_header,
            }
            at = name_start + name_len + extra_len + comment_len
        if not members:
            raise RuntimeError("The IPSW ZIP central directory is empty or malformed.")
        return members

    def member_bytes(self, member: dict[str, int]) -> bytes:
        local = self.read(member["header"], member["header"] + 30)
        if local[:4] != b"PK\x03\x04":
            raise RuntimeError("Invalid ZIP local-file header for BuildManifest.plist.")
        name_len, extra_len = struct.unpack_from("<HH", local, 26)
        offset = member["header"] + 30 + name_len + extra_len
        raw = self.read(offset, offset + member["csize"])
        if member["method"] == 8:
            raw = zlib.decompress(raw, -15)
        elif member["method"] != 0:
            raise RuntimeError(f"Unsupported BuildManifest compression method: {member['method']}.")
        if len(raw) != member["size"]:
            raise RuntimeError("BuildManifest.plist size does not match its ZIP directory entry.")
        return raw


def published_xnu_tags() -> set[str]:
    tags: set[str] = set()
    page = 1
    while True:
        url = (
            f"https://api.github.com/repos/{XNU_REPOSITORY}/tags"
            f"?per_page=100&page={page}"
        )
        request = urllib.request.Request(
            url,
            headers={
                "Accept": "application/vnd.github+json",
                "User-Agent": "ios-on-switch-lmao-preflight",
            },
        )
        with urllib.request.urlopen(request, timeout=60) as response:
            batch = json.load(response)
        if not batch:
            break
        tags.update(item["name"] for item in batch)
        if len(batch) < 100:
            break
        page += 1
    return tags


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--build", required=True)
    parser.add_argument("--product", required=True)
    parser.add_argument("--device-class", required=True)
    parser.add_argument("--xnu", required=True)
    args = parser.parse_args()

    print("== IPSW transport ==")
    remote = RemoteZip(args.url)
    print(f"IPSW size: {remote.size:,} bytes")
    print(f"Accept-Ranges header: {remote.accept_ranges or '(not advertised; actual range requests will be tested)'}")
    members = remote.members()
    print(f"ZIP members indexed: {len(members):,}")

    manifest_member = members.get("BuildManifest.plist")
    if manifest_member is None:
        raise RuntimeError("BuildManifest.plist is missing from the IPSW.")
    manifest = plistlib.loads(remote.member_bytes(manifest_member))

    actual_build = manifest.get("ProductBuildVersion")
    actual_version = manifest.get("ProductVersion")
    supported = manifest.get("SupportedProductTypes", [])
    if actual_build != args.build:
        raise RuntimeError(f"Wrong build: expected {args.build}, IPSW contains {actual_build}.")
    if args.product not in supported:
        raise RuntimeError(f"Product {args.product} is not supported by this IPSW: {supported}.")

    identities = [
        identity
        for identity in manifest.get("BuildIdentities", [])
        if identity.get("Info", {}).get("DeviceClass") == args.device_class
        and identity.get("Info", {}).get("RestoreBehavior") == "Erase"
    ]
    if not identities:
        raise RuntimeError(
            f"No Erase BuildIdentity found for device class {args.device_class}."
        )

    identity = identities[0]
    kernel_entry = identity.get("Manifest", {}).get("KernelCache", {})
    kernel_path = kernel_entry.get("Info", {}).get("Path")
    if not kernel_path or kernel_path not in members:
        raise RuntimeError("The selected BuildIdentity has no matching KernelCache ZIP member.")
    kernel = members[kernel_path]

    print("\n== Restore identity ==")
    print(f"Product version: {actual_version}")
    print(f"Product build: {actual_build}")
    print(f"Supported product types: {', '.join(supported)}")
    print(f"Selected device class: {args.device_class}")
    print(f"Restore behavior: {identity['Info']['RestoreBehavior']}")
    print(f"Kernelcache member: {kernel_path}")
    print(f"Kernelcache stored size: {kernel['csize']:,} bytes")
    print(f"Kernelcache uncompressed size: {kernel['size']:,} bytes")
    print("IPSW identity validation: PASS")

    expected_tag = f"xnu-{args.xnu}"
    print("\n== Apple XNU source availability ==")
    tags = published_xnu_tags()
    if expected_tag in tags:
        print(f"Exact upstream tag {expected_tag}: FOUND")
        print("XNU source gate: PASS (tag exists; source compatibility still requires build validation)")
    else:
        family = sorted(tag for tag in tags if tag.startswith("xnu-12377."))
        print(f"Exact upstream tag {expected_tag}: NOT FOUND")
        print(f"Published 12377 tags: {', '.join(family) if family else '(none returned)'}")
        print("XNU source gate: BLOCKED")
        print("No kernel build or image build was attempted.")
    print("\nPreflight complete. This workflow does not download IPSW payload members or run Bazel.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, RuntimeError, urllib.error.URLError) as error:
        print(f"::error::{error}")
        raise SystemExit(1)
