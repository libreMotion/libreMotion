#!/usr/bin/env python3
"""Deterministic multi-layer Mammotion firmware differ (pure Python stdlib).

Works natively on macOS and Linux without GNU readelf, objdump, or root mounts.

Layers:
1. 9-module version, hash, rollback, and FIT/FDT DTB matrix
2. Config and script unified diff (.cfg, .yaml, .json, .xml, .conf, .sh, fstab)
3. Protocol & schema diff:
   - Pure-Python ELF64 nanopb `*_field_info` + `R_AARCH64_ABS64`/`RELATIVE` relocation decoder
   - CycloneDDS `*_desc` descriptor size diff
   - Embedded protobuf `FileDescriptorProto` extractor & differ
   - Cross-check coverage against `--proto-dir` (default: `proto/vendor`)
4. Core ELF function symbol-size & high-signal `.rodata` string diff
5. Automated LibreMotion impact & action summary
"""

from __future__ import annotations

import argparse
import difflib
import hashlib
import json
import os
import re
import struct
import sys
from pathlib import Path
from typing import Any

CORE_BINARIES = (
    "libagl_capi.so",
    "agilex_navigation",
    "libmower_lidar_mapping_interface.so",
    "lidar",
    "imu",
    "camera",
    "mcuproxy",
    "embed_service",
    "system_io",
    "fota",
    "crash_monitor",
)

CONFIG_EXTS = {".cfg", ".yaml", ".yml", ".json", ".xml", ".conf", ".sh"}
CONFIG_NAMES = {"fstab", "wpa_supplicant.conf"}

PB_LTYPE_NAMES = {
    0x00: "bool",
    0x01: "int32",
    0x02: "uint32",
    0x03: "sint32",
    0x04: "fixed32",
    0x05: "fixed64",
    0x06: "bytes",
    0x07: "string",
    0x08: "message",
    0x09: "message",
    0x0A: "extension",
    0x0B: "bytes",
}

PROTO_TYPE_NAMES = {
    1: "double",
    2: "float",
    3: "int64",
    4: "uint64",
    5: "int32",
    6: "fixed64",
    7: "fixed32",
    8: "bool",
    9: "string",
    11: "message",
    12: "bytes",
    13: "uint32",
    14: "enum",
    15: "sfixed32",
    16: "sfixed64",
    17: "sint32",
    18: "sint64",
}

PROTO_LABEL_NAMES = {1: "optional", 2: "required", 3: "repeated"}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def parse_version_tuple(ver: str) -> tuple[int, ...] | None:
    nums = re.findall(r"\d+", ver)
    if not nums:
        return None
    return tuple(int(x) for x in nums[:5])


# ---------------------------------------------------------------------------
# Pure-Python ELF64 reader (aarch64 LE)
# ---------------------------------------------------------------------------

class Elf64:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.data = path.read_bytes()
        self.valid = len(self.data) >= 64 and self.data[:4] == b"\x7fELF" and self.data[4] == 2
        self.sections: dict[str, dict[str, Any]] = {}
        self.section_list: list[dict[str, Any]] = []
        self.symbols: dict[str, dict[str, Any]] = {}
        self.sym_by_addr: dict[int, str] = {}
        self.relas: dict[int, tuple[int, int, int]] = {}  # vma -> (type, sym_idx, addend)
        self.sym_tables: list[tuple[list[dict[str, Any]], int]] = []
        if self.valid:
            self._parse()

    def _cstr(self, base: int, off: int) -> str:
        start = base + off
        end = self.data.find(b"\x00", start)
        if end < 0:
            return ""
        return self.data[start:end].decode("utf-8", "replace")

    def _parse(self) -> None:
        d = self.data
        endian = "<" if d[5] == 1 else ">"
        e_shoff = struct.unpack_from(endian + "Q", d, 40)[0]
        e_shentsize, e_shnum, e_shstrndx = struct.unpack_from(endian + "HHH", d, 58)
        if e_shoff == 0 or e_shnum == 0 or e_shoff + e_shentsize * e_shnum > len(d):
            self.valid = False
            return

        shstr_off = struct.unpack_from(endian + "Q", d, e_shoff + e_shstrndx * e_shentsize + 24)[0]
        raw_secs = []
        for i in range(e_shnum):
            base = e_shoff + i * e_shentsize
            sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size, sh_link, sh_info, sh_addralign, sh_entsize = struct.unpack_from(
                endian + "IIQQQQIIQQ", d, base
            )
            name = self._cstr(shstr_off, sh_name)
            sec = {
                "index": i,
                "name": name,
                "type": sh_type,
                "addr": sh_addr,
                "offset": sh_offset,
                "size": sh_size,
                "link": sh_link,
                "entsize": sh_entsize,
            }
            raw_secs.append(sec)
            self.section_list.append(sec)
            if name:
                self.sections[name] = sec

        # Symbol tables (.dynsym = 11, .symtab = 2)
        for sec in raw_secs:
            if sec["type"] in (2, 11) and sec["entsize"] >= 24 and sec["link"] < len(raw_secs):
                str_off = raw_secs[sec["link"]]["offset"]
                count = sec["size"] // sec["entsize"]
                table = []
                for idx in range(count):
                    sb = sec["offset"] + idx * sec["entsize"]
                    st_name, st_info, _st_other, st_shndx, st_value, st_size = struct.unpack_from(
                        endian + "IBBHQQ", d, sb
                    )
                    sname = self._cstr(str_off, st_name) if st_name else ""
                    sym = {
                        "name": sname,
                        "type": st_info & 0xF,
                        "shndx": st_shndx,
                        "addr": st_value,
                        "size": st_size,
                    }
                    table.append(sym)
                    if sname and st_shndx != 0:
                        self.symbols[sname] = sym
                        if st_value != 0 and sname not in self.sym_by_addr.values():
                            self.sym_by_addr.setdefault(st_value, sname)
                sec["_syms"] = table

        # Rela sections (SHT_RELA = 4)
        for sec in raw_secs:
            if sec["type"] == 4 and sec["entsize"] >= 24 and sec["link"] < len(raw_secs):
                sym_table = raw_secs[sec["link"]].get("_syms", [])
                count = sec["size"] // sec["entsize"]
                for idx in range(count):
                    rb = sec["offset"] + idx * sec["entsize"]
                    r_offset, r_info, r_addend = struct.unpack_from(endian + "QQq", d, rb)
                    r_type = r_info & 0xFFFFFFFF
                    r_sym = r_info >> 32
                    sym_name = sym_table[r_sym]["name"] if r_sym < len(sym_table) else ""
                    self.relas[r_offset] = (r_type, r_sym, r_addend)
                    if sym_name:
                        self.relas[r_offset] = (r_type, r_sym, r_addend)  # keep tuple
                        self._rela_sym_names = getattr(self, "_rela_sym_names", {})
                        self._rela_sym_names[r_offset] = sym_name

    def read_vma(self, addr: int, size: int) -> bytes | None:
        for sec in self.section_list:
            if sec["addr"] and sec["type"] != 8:  # skip SHT_NOBITS
                if sec["addr"] <= addr and addr + size <= sec["addr"] + sec["size"]:
                    off = sec["offset"] + (addr - sec["addr"])
                    return self.data[off : off + size]
        return None

    def section_bytes(self, name: str) -> bytes:
        sec = self.sections.get(name)
        if not sec or sec["type"] == 8:
            return b""
        return self.data[sec["offset"] : sec["offset"] + sec["size"]]

    def rela_target_name(self, vma: int) -> str | None:
        rel = self.relas.get(vma)
        if not rel:
            return None
        r_type, _r_sym, r_addend = rel
        names = getattr(self, "_rela_sym_names", {})
        if r_type in (257, 1025, 1026) and vma in names and names[vma]:  # ABS64 / GLOB_DAT / JUMP_SLOT
            return names[vma]
        if r_type == 1027:  # R_AARCH64_RELATIVE
            return self.sym_by_addr.get(r_addend)
        return names.get(vma) or self.sym_by_addr.get(r_addend)


# ---------------------------------------------------------------------------
# Nanopb descriptor decoder
# ---------------------------------------------------------------------------

def decode_nanopb_type(pb_type: int, data_size: int) -> str:
    ltype = pb_type & 0x0F
    if ltype == 0x01:
        return "int64" if data_size == 8 else "int32"
    if ltype == 0x02:
        return "uint64" if data_size == 8 else "uint32"
    if ltype == 0x03:
        return "sint64" if data_size == 8 else "sint32"
    return PB_LTYPE_NAMES.get(ltype, f"type_{pb_type:#x}")


def decode_nanopb_label(pb_type: int) -> str:
    htype = pb_type & 0x30
    if htype == 0x20:
        return "repeated"
    if htype == 0x30:
        return "oneof"
    return ""


def parse_nanopb_messages(elf: Elf64) -> dict[str, dict[int, dict[str, Any]]]:
    """Decode every `*_field_info` table and resolve `*_submsg_info` pointers."""
    messages: dict[str, dict[int, dict[str, Any]]] = {}
    for sym_name, sym in elf.symbols.items():
        if not sym_name.endswith("_field_info") or sym["size"] < 4:
            continue
        msg_name = sym_name[: -len("_field_info")]
        raw = elf.read_vma(sym["addr"], sym["size"])
        if not raw or len(raw) % 4 != 0:
            continue
        words = struct.unpack("<" + "I" * (len(raw) // 4), raw)

        # Collect submsg pointer list if present.
        submsg_targets: list[str] = []
        sub_sym = elf.symbols.get(f"{msg_name}_submsg_info")
        if sub_sym and sub_sym["size"] >= 8:
            for off in range(0, sub_sym["size"], 8):
                target = elf.rela_target_name(sub_sym["addr"] + off)
                if not target:
                    ptr_raw = elf.read_vma(sub_sym["addr"] + off, 8)
                    if ptr_raw:
                        ptr = struct.unpack("<Q", ptr_raw)[0]
                        target = elf.sym_by_addr.get(ptr)
                if target:
                    for suf in ("_msg", "_field_info"):
                        if target.endswith(suf):
                            target = target[: -len(suf)]
                            break
                    submsg_targets.append(target)

        fields: dict[int, dict[str, Any]] = {}
        sub_idx = 0
        i = 0
        while i < len(words) and words[i] != 0:
            w0 = words[i]
            mode = w0 & 3
            nwords = (1, 2, 4, 8)[mode]
            if i + nwords > len(words):
                break
            pb_type = (w0 >> 8) & 0xFF
            tag = (w0 >> 2) & 0x3F
            if mode == 0:
                data_size = (w0 >> 28) & 0x0F
            elif mode == 1:
                data_size = (words[i + 1] >> 16) & 0xFFFF
            elif mode == 2:
                if tag == 0:
                    tag = (w0 >> 16) & 0xFFFF
                data_size = words[i + 2] if nwords > 2 else 0
            else:
                tag = (w0 >> 16) & 0xFFFF if tag == 0 else tag
                data_size = words[i + 3] if nwords > 3 else 0

            ftype = decode_nanopb_type(pb_type, data_size)
            label = decode_nanopb_label(pb_type)
            if (pb_type & 0x0F) in (0x08, 0x09) and sub_idx < len(submsg_targets):
                ftype = submsg_targets[sub_idx]
                sub_idx += 1
            elif (pb_type & 0x0F) in (0x08, 0x09):
                sub_idx += 1

            fields[tag] = {
                "tag": tag,
                "label": label,
                "type": ftype,
                "raw_type": f"0x{pb_type:02x}",
                "data_size": data_size,
            }
            i += nwords
        messages[msg_name] = fields
    return messages


def parse_dds_descriptors(elf: Elf64) -> dict[str, int]:
    return {name: sym["size"] for name, sym in elf.symbols.items() if name.endswith("_desc")}


# ---------------------------------------------------------------------------
# Embedded protobuf FileDescriptorProto extractor
# ---------------------------------------------------------------------------

def _pb_varint(buf: bytes, i: int) -> tuple[int, int]:
    v = 0
    s = 0
    while i < len(buf):
        b = buf[i]
        i += 1
        v |= (b & 0x7F) << s
        if not (b & 0x80):
            return v, i
        s += 7
    raise ValueError("truncated varint")


def _pb_fields(buf: bytes) -> list[tuple[int, int, Any]]:
    out = []
    i = 0
    while i < len(buf):
        tag, i = _pb_varint(buf, i)
        f, w = tag >> 3, tag & 7
        if w == 0:
            v, i = _pb_varint(buf, i)
            out.append((f, w, v))
        elif w == 2:
            ln, i = _pb_varint(buf, i)
            if i + ln > len(buf):
                raise ValueError("truncated bytes")
            out.append((f, w, buf[i : i + ln]))
            i += ln
        elif w == 5:
            out.append((f, w, buf[i : i + 4]))
            i += 4
        elif w == 1:
            out.append((f, w, buf[i : i + 8]))
            i += 8
        else:
            raise ValueError("unsupported wire type")
    return out


def _render_desc(v: bytes, indent: str = "") -> tuple[str, dict[str, list[str]]]:
    mfields = _pb_fields(v)
    mname = next((x[2].decode("utf-8", "replace") for x in mfields if x[0] == 1), "Unknown")
    lines = [f"{indent}message {mname} {{"]
    schema_map: dict[str, list[str]] = {mname: []}
    for mf, mw, mv in mfields:
        if mf == 3 and mw == 2:
            nested_txt, nested_map = _render_desc(mv, indent + "  ")
            lines.append(nested_txt)
            schema_map.update(nested_map)
        elif mf == 4 and mw == 2:
            ef = _pb_fields(mv)
            ename = next((x[2].decode("utf-8", "replace") for x in ef if x[0] == 1), "Enum")
            lines.append(f"{indent}  enum {ename} {{")
            for eff, efw, efv in ef:
                if eff == 2 and efw == 2:
                    vf = {x[0]: x[2] for x in _pb_fields(efv)}
                    lines.append(f"{indent}    {vf.get(1, b'').decode('utf-8', 'replace')} = {vf.get(2, 0)};")
            lines.append(f"{indent}  }}")
        elif mf == 2 and mw == 2:
            ff = {x[0]: x[2] for x in _pb_fields(mv)}
            fn_s = ff.get(1, b"").decode("utf-8", "replace")
            fnum = ff.get(3, 0)
            flab = PROTO_LABEL_NAMES.get(ff.get(4, 1), "")
            ftyp = ff.get(6, b"").decode("utf-8", "replace") or PROTO_TYPE_NAMES.get(ff.get(5, 0), "bytes")
            prefix = f"{flab} " if flab and flab != "optional" else ""
            lines.append(f"{indent}  {prefix}{ftyp.lstrip('.')} {fn_s} = {fnum};")
            schema_map[mname].append(f"{fn_s}={fnum}")
    lines.append(f"{indent}}}")
    return "\n".join(lines), schema_map


def extract_embedded_protos(path: Path) -> dict[str, dict[str, Any]]:
    data = path.read_bytes()
    protos: dict[str, dict[str, Any]] = {}
    for m in re.finditer(rb"\x0a([\x05-\x40])([A-Za-z0-9_./-]+\.proto)", data):
        name_len = m.group(1)[0]
        name_bytes = m.group(2)
        if len(name_bytes) != name_len:
            continue
        start = m.start()
        pos = start
        end = start
        while pos < min(len(data), start + 16384):
            if data[pos] == 0:
                break
            try:
                tag, pos2 = _pb_varint(data, pos)
            except ValueError:
                break
            fn, wt = tag >> 3, tag & 7
            if fn == 0 or fn > 15 or wt not in (0, 2):
                break
            try:
                if wt == 0:
                    _, pos = _pb_varint(data, pos2)
                else:
                    ln, pos3 = _pb_varint(data, pos2)
                    if ln > 16384 or pos3 + ln > len(data):
                        break
                    pos = pos3 + ln
            except ValueError:
                break
            end = pos
        blob = data[start:end]
        if len(blob) < 16:
            continue
        try:
            top = _pb_fields(blob)
            rendered = []
            schema_map: dict[str, list[str]] = {}
            for f, w, v in top:
                if f == 4 and w == 2:
                    txt, sm = _render_desc(v)
                    rendered.append(txt)
                    schema_map.update(sm)
                elif f == 5 and w == 2:
                    ef = _pb_fields(v)
                    ename = next((x[2].decode("utf-8", "replace") for x in ef if x[0] == 1), "Enum")
                    schema_map[ename] = []
                    lines = [f"enum {ename} {{"]
                    for eff, efw, efv in ef:
                        if eff == 2 and efw == 2:
                            vf = {x[0]: x[2] for x in _pb_fields(efv)}
                            vname = vf.get(1, b"").decode("utf-8", "replace")
                            vnum = vf.get(2, 0)
                            lines.append(f"  {vname} = {vnum};")
                            schema_map[ename].append(f"{vname}={vnum}")
                    lines.append("}")
                    rendered.append("\n".join(lines))
            if rendered:
                pname = name_bytes.decode("utf-8", "replace")
                protos[pname] = {
                    "size": len(blob),
                    "sha256": hashlib.sha256(blob).hexdigest(),
                    "text": "\n\n".join(rendered),
                    "messages": schema_map,
                }
        except Exception:
            continue
    return protos


# ---------------------------------------------------------------------------
# Proto coverage checker (`proto/vendor/*.proto`)
# ---------------------------------------------------------------------------

def load_proto_dir_coverage(proto_dir: Path) -> tuple[set[str], dict[str, set[int]]]:
    files: set[str] = set()
    msg_fields: dict[str, set[int]] = {}
    if not proto_dir.is_dir():
        return files, msg_fields
    for pf in sorted(proto_dir.glob("*.proto")):
        files.add(pf.name)
        text = pf.read_text(encoding="utf-8", errors="replace")
        stack: list[str] = []
        for raw in text.splitlines():
            line = raw.split("//", 1)[0].strip()
            m_msg = re.match(r"^(?:message|enum)\s+([A-Za-z0-9_]+)\s*\{", line)
            if m_msg:
                stack.append(m_msg.group(1))
                msg_fields.setdefault(m_msg.group(1), set())
                continue
            if line == "}" and stack:
                stack.pop()
                continue
            if stack:
                m_f = re.search(r"=\s*(\d+)\s*;", line)
                if m_f:
                    msg_fields.setdefault(stack[-1], set()).add(int(m_f.group(1)))
    return files, msg_fields


# ---------------------------------------------------------------------------
# Release tree discovery
# ---------------------------------------------------------------------------

def normalize_release_root(path: Path) -> dict[str, Any]:
    info: dict[str, Any] = {
        "root": path,
        "configs": {},
        "binaries": {},
        "manifest_modules": {},
        "boot_fit": None,
    }
    # Load manifest modules if manifest.json or release-summary.json exists.
    for cand in (path / "release-summary.json", path / "manifest.json", path / "manifest-full-midware.json"):
        if cand.is_file():
            try:
                data = json.loads(cand.read_text(encoding="utf-8"))
                if cand.name == "release-summary.json":
                    for m in data.get("modules", []):
                        key = m["file"].replace(".ota", "").replace(".full", "")
                        info["manifest_modules"][key] = {
                            "version": m.get("header_name", ""),
                            "sha256": m.get("payload_sha256") or m.get("sha256", ""),
                            "size": m.get("size", 0),
                        }
                        if "boot_fit" in m:
                            info["boot_fit"] = m["boot_fit"]
                    mdata = data.get("manifest_data")
                    if isinstance(mdata, dict):
                        _ingest_manifest_json(mdata, info["manifest_modules"])
                else:
                    _ingest_manifest_json(data, info["manifest_modules"])
            except Exception:
                pass

    # Also inspect raw .ota files if manifest didn't cover everything.
    for ota in sorted(path.glob("*.ota")):
        key = ota.name.replace(".full.ota", "").replace(".ota", "")
        if key not in info["manifest_modules"]:
            info["manifest_modules"][key] = {
                "version": "",
                "sha256": sha256_file(ota),
                "size": ota.stat().st_size,
            }

    # Walk unpacked directories (supports fs-app, unpacked-bins/app, fs-system, fs-hbre, etc.)
    skip_dirs = {"garden-backup", "parts", "lost+found", ".git"}
    for root, dirs, files in os.walk(path):
        dirs[:] = [d for d in sorted(dirs) if d not in skip_dirs]
        rpath = Path(root)
        for fname in sorted(files):
            fp = rpath / fname
            if not fp.is_file() or fp.is_symlink():
                continue
            rel = str(fp.relative_to(path))
            # Normalize prefix so stock `unpacked-bins/app/...` and OTA `fs-app/...` align.
            norm_rel = re.sub(r"^(?:unpacked-bins/app|fs-app_b|fs-app|fs-system_b|fs-system|fs-hbre_b|fs-hbre)/", "", rel)
            if fname in CORE_BINARIES:
                # Prefer non-backup copy.
                info["binaries"].setdefault(fname, fp)
            ext = fp.suffix.lower()
            if (ext in CONFIG_EXTS or fname in CONFIG_NAMES) and fp.stat().st_size <= 262_144:
                info["configs"].setdefault(norm_rel, fp)

    return info


def _ingest_manifest_json(data: Any, out: dict[str, dict[str, Any]]) -> None:
    items = []
    if isinstance(data, dict):
        if isinstance(data.get("fwInfo"), list):
            items = data["fwInfo"]
        elif isinstance(data.get("modules"), list):
            items = data["modules"]
        elif isinstance(data.get("params"), dict):
            for k in ("modules", "fwInfo", "fw_info"):
                if isinstance(data["params"].get(k), list):
                    items = data["params"][k]
                    break
    elif isinstance(data, list):
        items = data
    for it in items:
        if not isinstance(it, dict):
            continue
        mod_id = str(it.get("t") or it.get("type") or it.get("id") or "")
        name = str(it.get("c") or it.get("name") or it.get("module") or mod_id)
        key = f"{mod_id}-{name}" if mod_id and name and not name.startswith(mod_id) else name
        out[key] = {
            "version": str(it.get("v") or it.get("version") or ""),
            "sha256": str(it.get("h") or it.get("sha256") or it.get("md5") or ""),
            "size": int(it.get("size") or 0),
        }


# ---------------------------------------------------------------------------
# String extractor (filtered for high-signal log/error/config strings)
# ---------------------------------------------------------------------------

NOISE_RE = re.compile(r"^(?:[0-9a-fA-F]{6,}|/|lib[a-z0-9_]+\.so|_Z[A-Z0-9_]+|std::|__)")
SIGNAL_RE = re.compile(
    r"(?:fail|err|warn|stuck|timeout|collision|ignore|reject|collapse|guard|retry|escape|"
    r"no_point|relocal|visibility|on_dock|child|reverse|session|handshake|lift|bumper|"
    r"panic|abort|meminfo|MemAvailable|proto\s+RSN|WPA|WAP|zst)",
    re.IGNORECASE,
)


def extract_rodata_signals(elf: Elf64) -> set[str]:
    blob = elf.section_bytes(".rodata")
    if not blob:
        return set()
    out: set[str] = set()
    for m in re.finditer(rb"[ -~]{10,120}", blob):
        s = m.group(0).decode("ascii", "ignore").strip()
        if NOISE_RE.search(s):
            continue
        if SIGNAL_RE.search(s):
            out.add(s)
    return out


# ---------------------------------------------------------------------------
# Main diff builder
# ---------------------------------------------------------------------------

def map_impact(changed_configs: list[str], changed_msgs: list[str], changed_bins: list[str], rodata_added: dict[str, list[str]]) -> list[str]:
    impacts: list[str] = []
    joined_cfg = " ".join(changed_configs).lower()
    joined_msg = " ".join(changed_msgs)
    joined_str = " ".join(v for vals in rodata_added.values() for v in vals).lower()

    if any(k in joined_msg for k in ("MctlDriver", "batchcfg", "ChildProtection", "ReverseMode", "DrvSession")):
        impacts.append("`proto/vendor/luba_nanopb.proto` & `crates/libremotion-mammotion/src/luba_codec.rs`: verify new MctlDriver/batchcfg fields")
    if "map.proto" in joined_msg or "pointcloud.proto" in joined_msg or "libmower_lidar_mapping_interface.so" in changed_bins:
        impacts.append("`proto/vendor/{map,pointcloud}.proto` & `crates/libremotion-nav/src/{ndt,scan_context}.rs`: inspect SLAM/map schema updates")
    if "mn26002" in joined_cfg or "agilex_navigation" in changed_bins or "liftmotorstuck" in joined_str or "back collision" in joined_str or "merge area collapse" in joined_str:
        impacts.append("`crates/libremotion-nav/src/{controller,obstacle}.rs` & `crates/libremotion-map/src/geometry.rs`: port nav/kinematic/safety fixes")
    if "relocalization.yaml" in joined_cfg or "visibility_filter" in joined_str or "on_dock" in joined_str:
        impacts.append("`crates/libremotion-nav/src/scan_context.rs` & `crates/libremotion-hw/src/native.rs`: verify relocalization & occlusion filtering")
    if "lidar" in changed_bins or "lidar_motion_proto.yaml" in joined_cfg or "no_point_cloud" in joined_str:
        impacts.append("`crates/libremotion-hw/src/{lidar_ak1,native}.rs`: verify AK1 framing, blind sectors & point-cloud watchdog")
    if "mcuproxy" in changed_bins or "io_map.json" in joined_cfg:
        impacts.append("`crates/libremotion-hw/src/{mcu_uart,chassis,native}.rs`: verify MCU msg_type mappings & heartbeat handlers")
    if "fstab" in joined_cfg or "wpa_supplicant" in joined_cfg:
        impacts.append("`nix/module-yuka.nix`: check mount options (e.g. `noatime`) and wireless defaults")
    if "fota" in changed_bins or "system_io" in changed_bins:
        impacts.append("`crates/libremotion-mammotion/src/security_filter.rs`: confirm OTA/SSH/debug services remain blocked (403)")
    return impacts


def build_diff(old_dir: Path, new_dir: Path, proto_dir: Path) -> dict[str, Any]:
    old = normalize_release_root(old_dir)
    new = normalize_release_root(new_dir)
    proto_files, proto_msgs = load_proto_dir_coverage(proto_dir)

    # 1. Module matrix
    mod_keys = sorted(set(old["manifest_modules"]) | set(new["manifest_modules"]))
    module_matrix = []
    for k in mod_keys:
        om = old["manifest_modules"].get(k, {})
        nm = new["manifest_modules"].get(k, {})
        ov, nv = om.get("version", ""), nm.get("version", "")
        oh, nh = om.get("sha256", ""), nm.get("sha256", "")
        status = "unchanged"
        if not om:
            status = "added"
        elif not nm:
            status = "removed"
        elif ov and nv and ov != nv:
            ot, nt = parse_version_tuple(ov), parse_version_tuple(nv)
            if ot and nt and nt < ot:
                status = "ROLLBACK"
            else:
                status = "upgraded"
        elif oh and nh and oh != nh:
            status = "changed_hash"
        module_matrix.append({
            "module": k,
            "old_version": ov,
            "new_version": nv,
            "old_hash": oh[:12],
            "new_hash": nh[:12],
            "status": status,
        })

    # 2. Config diffs
    cfg_diffs: list[dict[str, Any]] = []
    changed_cfg_paths: list[str] = []
    common_cfgs = sorted(set(old["configs"]) | set(new["configs"]))
    for rel in common_cfgs:
        op = old["configs"].get(rel)
        np = new["configs"].get(rel)
        if op and np:
            ot = op.read_text(encoding="utf-8", errors="replace").splitlines()
            nt = np.read_text(encoding="utf-8", errors="replace").splitlines()
            if ot != nt:
                changed_cfg_paths.append(rel)
                udiff = list(difflib.unified_diff(ot, nt, fromfile=f"old/{rel}", tofile=f"new/{rel}", lineterm="", n=2))
                cfg_diffs.append({"path": rel, "status": "modified", "diff": udiff[:120]})
        elif np and not op:
            changed_cfg_paths.append(rel)
            cfg_diffs.append({"path": rel, "status": "added", "diff": []})

    # 3. Protocol & schema diffs
    nanopb_changes: list[dict[str, Any]] = []
    dds_changes: list[dict[str, Any]] = []
    embedded_proto_changes: list[dict[str, Any]] = []
    changed_msg_names: list[str] = []

    if "libagl_capi.so" in old["binaries"] or "libagl_capi.so" in new["binaries"]:
        o_capi = Elf64(old["binaries"]["libagl_capi.so"]) if "libagl_capi.so" in old["binaries"] else None
        n_capi = Elf64(new["binaries"]["libagl_capi.so"]) if "libagl_capi.so" in new["binaries"] else None
        o_npb = parse_nanopb_messages(o_capi) if o_capi and o_capi.valid else {}
        n_npb = parse_nanopb_messages(n_capi) if n_capi and n_capi.valid else {}
        for mname in sorted(set(o_npb) | set(n_npb)):
            of = o_npb.get(mname)
            nf = n_npb.get(mname)
            if of == nf:
                continue
            if nf and not of:
                covered = mname in proto_msgs and set(nf.keys()).issubset(proto_msgs[mname])
                changed_msg_names.append(mname)
                nanopb_changes.append({
                    "message": mname,
                    "status": "added",
                    "covered_in_proto": covered,
                    "added_fields": [nf[t] for t in sorted(nf)],
                })
            elif of and nf:
                added_tags = sorted(set(nf) - set(of))
                removed_tags = sorted(set(of) - set(nf))
                if added_tags or removed_tags:
                    covered = mname in proto_msgs and set(added_tags).issubset(proto_msgs[mname])
                    changed_msg_names.append(mname)
                    nanopb_changes.append({
                        "message": mname,
                        "status": "modified",
                        "covered_in_proto": covered,
                        "added_fields": [nf[t] for t in added_tags],
                        "removed_tags": removed_tags,
                    })

        o_dds = parse_dds_descriptors(o_capi) if o_capi and o_capi.valid else {}
        n_dds = parse_dds_descriptors(n_capi) if n_capi and n_capi.valid else {}
        for dname in sorted(set(o_dds) | set(n_dds)):
            osize = o_dds.get(dname)
            nsize = n_dds.get(dname)
            if osize != nsize:
                dds_changes.append({"symbol": dname, "old_size": osize, "new_size": nsize})

    # Embedded FileDescriptorProto across all common/new binaries.
    for bname in sorted(set(old["binaries"]) | set(new["binaries"])):
        op = extract_embedded_protos(old["binaries"][bname]) if bname in old["binaries"] else {}
        np = extract_embedded_protos(new["binaries"][bname]) if bname in new["binaries"] else {}
        for pname in sorted(set(op) | set(np)):
            o_ent = op.get(pname)
            n_ent = np.get(pname)
            if o_ent and n_ent and o_ent["sha256"] == n_ent["sha256"]:
                continue
            covered = pname in proto_files
            if n_ent and not o_ent:
                changed_msg_names.append(pname)
                embedded_proto_changes.append({
                    "binary": bname,
                    "proto": pname,
                    "status": "added",
                    "size": n_ent["size"],
                    "covered_in_proto": covered,
                    "preview": n_ent["text"].splitlines()[:30],
                })
            elif o_ent and n_ent:
                changed_msg_names.append(pname)
                udiff = list(difflib.unified_diff(
                    o_ent["text"].splitlines(),
                    n_ent["text"].splitlines(),
                    fromfile=f"old/{pname}",
                    tofile=f"new/{pname}",
                    lineterm="",
                    n=2,
                ))
                embedded_proto_changes.append({
                    "binary": bname,
                    "proto": pname,
                    "status": "modified",
                    "old_size": o_ent["size"],
                    "new_size": n_ent["size"],
                    "covered_in_proto": covered,
                    "diff": udiff[:60],
                })

    # 4. Core binary hashes + high-signal .rodata string diffs
    binary_diffs: list[dict[str, Any]] = []
    changed_bins: list[str] = []
    rodata_added_map: dict[str, list[str]] = {}
    for bname in CORE_BINARIES:
        op = old["binaries"].get(bname)
        np = new["binaries"].get(bname)
        if not op and not np:
            continue
        if op and np:
            oh, nh = sha256_file(op), sha256_file(np)
            if oh == nh:
                continue
            changed_bins.append(bname)
            oe, ne = Elf64(op), Elf64(np)
            osig = extract_rodata_signals(oe) if oe.valid else set()
            nsig = extract_rodata_signals(ne) if ne.valid else set()
            added_strs = sorted(nsig - osig)[:40]
            removed_strs = sorted(osig - nsig)[:20]
            rodata_added_map[bname] = added_strs
            o_text = oe.sections.get(".text", {}).get("size", 0) if oe.valid else 0
            n_text = ne.sections.get(".text", {}).get("size", 0) if ne.valid else 0
            binary_diffs.append({
                "binary": bname,
                "status": "modified",
                "old_size": op.stat().st_size,
                "new_size": np.stat().st_size,
                "text_delta": n_text - o_text,
                "added_strings": added_strs,
                "removed_strings": removed_strs,
            })
        elif np and not op:
            changed_bins.append(bname)
            binary_diffs.append({
                "binary": bname,
                "status": "added",
                "new_size": np.stat().st_size,
            })

    impacts = map_impact(changed_cfg_paths, changed_msg_names, changed_bins, rodata_added_map)
    return {
        "old_path": str(old_dir),
        "new_path": str(new_dir),
        "proto_dir": str(proto_dir),
        "module_matrix": module_matrix,
        "config_diffs": cfg_diffs,
        "nanopb_changes": nanopb_changes,
        "dds_changes": dds_changes,
        "embedded_proto_changes": embedded_proto_changes,
        "binary_diffs": binary_diffs,
        "impacts": impacts,
    }


def render_markdown(report: dict[str, Any]) -> str:
    lines: list[str] = [
        "# Mammotion Firmware Diff Report",
        "",
        f"- Old: `{report['old_path']}`",
        f"- New: `{report['new_path']}`",
        f"- Proto check: `{report['proto_dir']}`",
        "",
        "## 1. Module Matrix",
        "",
        "| Module | Old | New | Status |",
        "| --- | --- | --- | --- |",
    ]
    for m in report["module_matrix"]:
        ov = m["old_version"] or m["old_hash"] or "-"
        nv = m["new_version"] or m["new_hash"] or "-"
        lines.append(f"| `{m['module']}` | `{ov}` | `{nv}` | **{m['status']}** |")

    lines.extend(["", "## 2. Protocol & Schema Changes", ""])
    if not report["nanopb_changes"] and not report["embedded_proto_changes"] and not report["dds_changes"]:
        lines.append("No protocol/schema changes detected in scanned binaries.")
    for nc in report["nanopb_changes"]:
        cov = "COVERED in proto/vendor" if nc["covered_in_proto"] else "MISSING in proto/vendor"
        lines.append(f"- **nanopb `{nc['message']}`** ({nc['status']}) [{cov}]")
        for f in nc.get("added_fields", []):
            lbl = f"{f['label']} " if f["label"] else ""
            lines.append(f"  - `+ {lbl}{f['type']} field_{f['tag']} = {f['tag']};`")
    for pc in report["embedded_proto_changes"]:
        cov = "COVERED in proto/vendor" if pc["covered_in_proto"] else "MISSING in proto/vendor"
        lines.append(f"- **proto `{pc['proto']}`** in `{pc['binary']}` ({pc['status']}) [{cov}]")
        for d in pc.get("diff", [])[:25]:
            lines.append(f"  `{d}`")
    for dc in report["dds_changes"]:
        lines.append(f"- **DDS `{dc['symbol']}`**: {dc['old_size']} -> {dc['new_size']} bytes")

    lines.extend(["", "## 3. Configuration & Script Diffs", ""])
    if not report["config_diffs"]:
        lines.append("No configuration file differences found.")
    for cd in report["config_diffs"]:
        lines.append(f"### `{cd['path']}` ({cd['status']})")
        if cd.get("diff"):
            lines.append("```diff")
            lines.extend(cd["diff"][:60])
            lines.append("```")

    lines.extend(["", "## 4. Core Binary & String Diffs", ""])
    if not report["binary_diffs"]:
        lines.append("No core binary differences found.")
    for bd in report["binary_diffs"]:
        if bd["status"] == "modified":
            lines.append(
                f"### `{bd['binary']}` ({bd['old_size']} -> {bd['new_size']} B, `.text` {bd['text_delta']:+d} B)"
            )
            for s in bd.get("added_strings", [])[:15]:
                lines.append(f"- `+` `{s}`")
        else:
            lines.append(f"### `{bd['binary']}` (added, {bd['new_size']} B)")

    lines.extend(["", "## 5. LibreMotion Impact Summary", ""])
    if not report["impacts"]:
        lines.append("No LibreMotion subsystem impacts flagged.")
    for imp in report["impacts"]:
        lines.append(f"- {imp}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Multi-layer Mammotion firmware differ.")
    ap.add_argument("old_path", help="Old firmware tree (stock dump, unpacked OTA, or OTA dir)")
    ap.add_argument("new_path", help="New firmware tree (unpacked OTA or OTA dir)")
    ap.add_argument("--proto-dir", default="proto/vendor", help="Path to LibreMotion proto/vendor directory")
    ap.add_argument("--format", choices=("markdown", "json"), default="markdown")
    ap.add_argument("--out", help="Optional output file path")
    args = ap.parse_args()

    old_p = Path(args.old_path).resolve()
    new_p = Path(args.new_path).resolve()
    proto_p = Path(args.proto_dir).resolve()
    if not old_p.exists() or not new_p.exists():
        print("error: both old_path and new_path must exist", file=sys.stderr)
        return 1

    report = build_diff(old_p, new_p, proto_p)
    output = json.dumps(report, indent=2) + "\n" if args.format == "json" else render_markdown(report)
    if args.out:
        Path(args.out).write_text(output, encoding="utf-8")
        print(f"[done] wrote {args.out}")
    else:
        sys.stdout.write(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
