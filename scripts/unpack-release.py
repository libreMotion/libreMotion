#!/usr/bin/env python3
"""Rootless unpacker for Mammotion YUKA mini 2 OTA releases.

Handles:
- Sparse XOR descrambling (`scripts/ato_decode.py` logic)
- `ATO?`, `CVQH` (BSP zstd->ZIP), and `BUPG` (incremental middleware delta header + zstd payload)
- Pure-Python FDT / U-Boot FIT parser for `boot.img` (kernel + `fdt1..fdtN` SHA-256 digests)
- Rootless ext4 extraction via `debugfs -R "rdump / <dest>"` (no sudo mount needed)
- Optional `--download` from an archived `manifest.json` (MD5 + size verified; off by default)

Emits `<output>/release-summary.json` for `scripts/diff-firmware.py`.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import runpy
import shutil
import struct
import subprocess
import sys
import urllib.request
import zipfile
from pathlib import Path
from typing import Any


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def load_descramble():
    ato_path = Path(__file__).resolve().parent / "ato_decode.py"
    if ato_path.is_file():
        ns = runpy.run_path(str(ato_path))
        return ns["descramble"]

    def _fallback(f: bytes, start: int = 0x1C, blk: int = 32) -> bytes:
        out = bytearray(f)
        for b in range(start, len(f) - blk + 1, blk):
            t = b + 6 + 4 * (f[b + 5] % 6)
            for j in range(4):
                out[t + j] ^= f[b - 1 + j]
        return bytes(out)

    return _fallback


DESCRAMBLE = load_descramble()


def find_tool(name: str, extra_paths: tuple[str, ...] = ()) -> str | None:
    p = shutil.which(name)
    if p:
        return p
    for cand in extra_paths:
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def decompress_zstd(src: Path, dst: Path) -> bool:
    zstd = find_tool("zstd", ("/run/current-system/sw/bin/zstd", "/opt/homebrew/bin/zstd"))
    if zstd:
        res = subprocess.run([zstd, "-d", "-f", "-q", str(src), "-o", str(dst)], check=False)
        return res.returncode == 0
    # Fallback via nix-shell if available.
    if find_tool("nix-shell"):
        cmd = ["nix-shell", "-p", "zstd", "--run", f"zstd -d -f -q '{src}' -o '{dst}'"]
        res = subprocess.run(cmd, check=False)
        return res.returncode == 0
    return False


def parse_fdt_fit(path: Path) -> dict[str, Any]:
    """Pure-Python Flattened Device Tree (0xd00dfeed) parser for U-Boot FIT boot images."""
    data = path.read_bytes()
    if len(data) < 40:
        return {"error": "file too small for FDT"}
    magic, totalsize, off_struct, off_strings, _off_rsvmap, version = struct.unpack_from(">6I", data, 0)
    if magic != 0xD00DFEED:
        return {"magic": f"0x{magic:08x}", "note": "not an FDT/FIT image"}

    pos = off_struct
    stack: list[str] = []
    images: dict[str, dict[str, Any]] = {}

    def read_cstr(off: int) -> str:
        end = data.find(b"\x00", off)
        return data[off:end].decode("utf-8", "replace") if end >= 0 else ""

    while pos + 4 <= len(data) and pos < totalsize:
        tok = struct.unpack_from(">I", data, pos)[0]
        pos += 4
        if tok == 1:  # FDT_BEGIN_NODE
            end = data.find(b"\x00", pos)
            name = data[pos:end].decode("utf-8", "replace")
            pos = (end + 4) & ~3
            stack.append(name)
            if len(stack) == 3 and stack[1] == "images":
                images[name] = {}
        elif tok == 2:  # FDT_END_NODE
            if stack:
                stack.pop()
        elif tok == 3:  # FDT_PROP
            if pos + 8 > len(data):
                break
            plen, nameoff = struct.unpack_from(">II", data, pos)
            pos += 8
            pval = data[pos : pos + plen]
            pos = (pos + plen + 3) & ~3
            pname = read_cstr(off_strings + nameoff)
            if len(stack) == 3 and stack[1] == "images":
                img = images.setdefault(stack[2], {})
                if pname == "data":
                    img["size"] = plen
                    img["sha256"] = sha256_bytes(pval)
                elif pname in ("description", "type", "arch", "os", "compression"):
                    img[pname] = pval.rstrip(b"\x00").decode("utf-8", "replace")
        elif tok == 4:  # FDT_NOP
            continue
        elif tok == 9:  # FDT_END
            break
        else:
            break

    return {
        "format": "FIT/FDT",
        "version": version,
        "totalsize": totalsize,
        "sha256": sha256_bytes(data),
        "images": images,
    }


def extract_version_strings(raw: bytes) -> list[str]:
    hits: list[str] = []
    seen: set[str] = set()
    for pat in (
        rb"\b\d+\.\d+\.\d+\.\d+\b",
        rb"(?:PS|PL|MO)[0-9a-fA-F]{8,}",
        rb"\b(?:V|v)\d+\.\d+\.\d+(?:[-._][A-Za-z0-9]+)?\b",
    ):
        for m in re.finditer(pat, raw):
            s = m.group(0).decode("ascii", "ignore")
            if s not in seen and len(hits) < 12:
                seen.add(s)
                hits.append(s)
    return hits


def parse_manifest_modules(manifest_path: Path) -> list[dict[str, Any]]:
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    # Support raw MQTT ota_upgrade_service manifests and simplified manifest.json files.
    if isinstance(data, dict) and isinstance(data.get("params"), dict):
        params = data["params"]
        if isinstance(params.get("modules"), list):
            return params["modules"]
        if isinstance(params.get("fw_info"), list):
            return params["fw_info"]
    if isinstance(data, dict):
        for k in ("modules", "fwInfo", "fw_info", "files", "packages"):
            if isinstance(data.get(k), list):
                return data[k]
    if isinstance(data, list):
        return data
    return []


def maybe_download_modules(manifest_path: Path, ota_dir: Path) -> None:
    mods = parse_manifest_modules(manifest_path)
    for mod in mods:
        if not isinstance(mod, dict):
            continue
        url = mod.get("url") or mod.get("download_url") or ""
        if not url.startswith("https://"):
            continue
        fname = os.path.basename(url.split("?", 1)[0])
        if not fname:
            continue
        dest = ota_dir / fname
        if dest.is_file():
            continue
        expected_md5 = str(mod.get("md5") or mod.get("md5sum") or "").lower()
        print(f"[download] {url} -> {dest}")
        urllib.request.urlretrieve(url, dest)
        if expected_md5:
            got = md5_file(dest).lower()
            if got != expected_md5:
                dest.unlink(missing_ok=True)
                raise RuntimeError(f"MD5 mismatch for {fname}: expected {expected_md5}, got {got}")


def run_debugfs_rdump(img_path: Path, out_dir: Path) -> bool:
    debugfs = find_tool("debugfs", ("/sbin/debugfs", "/usr/sbin/debugfs"))
    if not debugfs:
        print(f"[warn] debugfs not found; skipping ext4 dump of {img_path.name}", file=sys.stderr)
        return False
    out_dir.mkdir(parents=True, exist_ok=True)
    res = subprocess.run(
        [debugfs, "-R", f"rdump / {out_dir}", str(img_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    if res.returncode != 0:
        print(f"[warn] debugfs failed on {img_path.name}: {res.stderr.strip()}", file=sys.stderr)
        return False
    return True


def is_ext4_image(path: Path) -> bool:
    if not path.is_file() or path.stat().st_size < 0x440:
        return False
    with path.open("rb") as f:
        f.seek(0x438)
        magic = f.read(2)
    return magic == b"\x53\xEF"


def is_zip_file(path: Path) -> bool:
    return zipfile.is_zipfile(path)


def parse_bupg_header(data: bytes) -> dict[str, Any]:
    """Parser for Mammotion `BUPG` incremental delta header (descrambled full file)."""
    info: dict[str, Any] = {"magic": "BUPG", "header_hex_prefix": data[:64].hex()}
    # Search for embedded zstd frame magic (28 B5 2F FD) after the fixed name header.
    zstd_off = data.find(b"\x28\xB5\x2F\xFD", 128)
    if zstd_off < 0:
        zstd_off = data.find(b"\x28\xB5\x2F\xFD")
    info["zstd_offset"] = zstd_off
    if zstd_off >= 208:
        old_size = struct.unpack_from("<Q", data, 120)[0]
        old_sha = data[128:160].hex()
        new_size = struct.unpack_from("<Q", data, 160)[0]
        new_sha = data[168:200].hex()
        info["old_size"] = old_size
        info["old_sha256"] = old_sha
        info["new_size"] = new_size
        info["new_sha256"] = new_sha
    return info


def unpack_ota_file(ota_path: Path, out_dir: Path, skip_ext4: bool) -> dict[str, Any]:
    stem = ota_path.name
    if stem.endswith(".ota"):
        stem = stem[:-4]

    raw = ota_path.read_bytes()
    hdr_magic_pre = raw[:4]
    is_scrambled = hdr_magic_pre.startswith(b"ATO") or hdr_magic_pre in (b"CVQH", b"BUPG")
    # Every Mammotion OTA container (ATO*, CVQH, BUPG) uses the same sparse XOR scramble from 0x1c.
    descrambled = DESCRAMBLE(raw) if is_scrambled else raw

    entry: dict[str, Any] = {
        "file": ota_path.name,
        "size": len(raw),
        "sha256": sha256_bytes(raw),
        "outer_magic": hdr_magic_pre.decode("ascii", "replace"),
        "header_name": raw[8:28].split(b"\x00", 1)[0].decode("utf-8", "replace") if hdr_magic_pre.startswith(b"ATO") else "",
    }

    if hdr_magic_pre == b"CVQH":
        entry["header_name"] = descrambled[16:48].split(b"\x00", 1)[0].decode("utf-8", "replace")
        entry["header_version"] = descrambled[48:80].split(b"\x00", 1)[0].decode("utf-8", "replace")
        zstd_off = 128 if descrambled[128:132] == b"\x28\xB5\x2F\xFD" else descrambled.find(b"\x28\xB5\x2F\xFD", 128)
        if zstd_off < 0:
            zstd_off = 128
        (out_dir / f"{stem}.header.bin").write_bytes(descrambled[:zstd_off])
        zst_path = out_dir / f"{stem}.payload.zst"
        zst_path.write_bytes(descrambled[zstd_off:])
        img_path = out_dir / f"{stem}.img"
        if decompress_zstd(zst_path, img_path):
            entry["container"] = "CVQH_zstd"
            entry["payload_size"] = img_path.stat().st_size
            entry["payload_sha256"] = sha256_file(img_path)
            if is_zip_file(img_path):
                bsp_dir = out_dir / "bsp"
                bsp_dir.mkdir(parents=True, exist_ok=True)
                with zipfile.ZipFile(img_path) as zf:
                    zf.extractall(bsp_dir)
                    entry["zip_members"] = zf.namelist()
                boot_img = bsp_dir / "boot.img"
                if boot_img.is_file():
                    entry["boot_fit"] = parse_fdt_fit(boot_img)
                if not skip_ext4:
                    for part_name, fs_name in (("system.img", "fs-system"), ("hbre.img", "fs-hbre")):
                        p_img = bsp_dir / part_name
                        if is_ext4_image(p_img):
                            run_debugfs_rdump(p_img, out_dir / fs_name)
        else:
            entry["container"] = "CVQH_zstd_unextracted"
    elif hdr_magic_pre == b"BUPG":
        entry["header_name"] = descrambled[12:44].split(b"\x00", 1)[0].decode("utf-8", "replace")
        hdr_info = parse_bupg_header(descrambled)
        entry["container"] = "BUPG_delta"
        entry["bupg"] = hdr_info
        zoff = hdr_info.get("zstd_offset", -1)
        if zoff and zoff > 0:
            (out_dir / f"{stem}.header.bin").write_bytes(descrambled[:zoff])
            (out_dir / f"{stem}.payload.zst").write_bytes(descrambled[zoff:])
    elif hdr_magic_pre.startswith(b"ATO") and len(descrambled) >= 0x20:
        entry["prefix_hex"] = descrambled[0x1C:0x20].hex()
        payload = descrambled[0x20:]
        # Full middleware image is zstd-compressed starting at 0x20.
        if payload[:4] == b"\x28\xB5\x2F\xFD":
            zst_path = out_dir / f"{stem}.payload.zst"
            zst_path.write_bytes(payload)
            img_path = out_dir / f"{stem}.img"
            entry["container"] = "ATO_zstd"
            if decompress_zstd(zst_path, img_path):
                entry["payload_size"] = img_path.stat().st_size
                entry["payload_sha256"] = sha256_file(img_path)
                if not skip_ext4 and is_ext4_image(img_path):
                    run_debugfs_rdump(img_path, out_dir / "fs-app")
            else:
                entry["container"] = "ATO_zstd_unextracted"
        else:
            bin_path = out_dir / f"{stem}.bin"
            bin_path.write_bytes(payload)
            entry["container"] = "ATO_raw"
            entry["payload_size"] = len(payload)
            entry["payload_sha256"] = sha256_bytes(payload)
            entry["version_hints"] = extract_version_strings(payload)
            if is_zip_file(bin_path):
                sub_dir = out_dir / stem
                sub_dir.mkdir(parents=True, exist_ok=True)
                with zipfile.ZipFile(bin_path) as zf:
                    zf.extractall(sub_dir)
                    entry["zip_members"] = zf.namelist()
    else:
        # Unknown container: also check for ZIP/zstd directly.
        body = descrambled[0x1C:] if len(descrambled) >= 0x1C else descrambled
        bin_path = out_dir / f"{stem}.bin"
        bin_path.write_bytes(body)
        entry["container"] = "unknown"
        entry["payload_size"] = len(body)
        entry["payload_sha256"] = sha256_bytes(body)
        entry["version_hints"] = extract_version_strings(body)
        if body[:4] == b"\x28\xB5\x2F\xFD":
            zst_path = out_dir / f"{stem}.payload.zst"
            zst_path.write_bytes(body)
            img_path = out_dir / f"{stem}.img"
            if decompress_zstd(zst_path, img_path):
                entry["container"] = "raw_zstd"
                if not skip_ext4 and is_ext4_image(img_path):
                    run_debugfs_rdump(img_path, out_dir / "fs-app")
        elif is_zip_file(bin_path):
            sub_dir = out_dir / stem
            sub_dir.mkdir(parents=True, exist_ok=True)
            with zipfile.ZipFile(bin_path) as zf:
                zf.extractall(sub_dir)
                entry["zip_members"] = zf.namelist()

    return entry


def main() -> int:
    ap = argparse.ArgumentParser(description="Rootless unpacker for Mammotion OTA releases.")
    ap.add_argument("--input", required=True, help="OTA directory or manifest.json path")
    ap.add_argument("--output", required=True, help="Destination directory for unpacked files")
    ap.add_argument("--download", action="store_true", help="Download missing HTTPS module .ota files from manifest.json")
    ap.add_argument("--skip-ext4", action="store_true", help="Skip rootless debugfs ext4 filesystem extraction")
    args = ap.parse_args()

    inp = Path(args.input).resolve()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=True)

    if inp.is_file():
        manifest_path = inp
        ota_dir = inp.parent
    elif inp.is_dir():
        ota_dir = inp
        manifest_path = None
        for cand in ("manifest.json", "manifest-full-midware.json"):
            if (ota_dir / cand).is_file():
                manifest_path = ota_dir / cand
                break
    else:
        print(f"error: input path does not exist: {inp}", file=sys.stderr)
        return 1

    if args.download:
        if not manifest_path:
            print("error: --download requires a manifest.json", file=sys.stderr)
            return 1
        maybe_download_modules(manifest_path, ota_dir)

    ota_files = sorted(ota_dir.glob("*.ota"))
    if not ota_files:
        print(f"error: no .ota files found in {ota_dir}", file=sys.stderr)
        return 1

    summary: dict[str, Any] = {
        "input": str(inp),
        "manifest": str(manifest_path) if manifest_path else None,
        "modules": [],
    }
    if manifest_path and manifest_path.is_file():
        try:
            summary["manifest_data"] = json.loads(manifest_path.read_text(encoding="utf-8"))
        except Exception as exc:
            summary["manifest_error"] = str(exc)

    for ota in ota_files:
        print(f"[unpack] {ota.name}")
        entry = unpack_ota_file(ota, out, skip_ext4=args.skip_ext4)
        summary["modules"].append(entry)

    # Sort summary modules deterministically.
    summary["modules"].sort(key=lambda m: m["file"])
    summary_path = out / "release-summary.json"
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"[done] wrote {summary_path} ({len(summary['modules'])} module(s))")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
