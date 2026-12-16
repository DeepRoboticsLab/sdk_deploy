#!/usr/bin/env python3
"""
Single-subprocess configure helper for drdds (ROS 2 Humble & Jazzy compatible).
In one lightweight Python invocation (no `import numpy`, no `import em`, no `import lark`):
  1. Probes Python3, NumPy include/version (via find_spec), and PYTHON_INSTALL_DIR.
  2. Detects heterogeneous big.LITTLE CPU topology (e.g., RK3588 4xA76 + 4xA55) while
     strictly respecting existing taskset / sched_getaffinity masks.
  3. Parses package.xml -> ament_cmake_core/package.cmake (identical to parse_package_xml.py).
  4. Adapts .msg/.srv files -> .idl files + <target>.idls in pure Python (byte-identical to
     rosidl_adapter; returns idl_ok=0 for automatic upstream fallback on any unknown syntax).
"""
import argparse
import importlib.util
import os
import re
import sys
import sysconfig
import xml.etree.ElementTree as ET
from pathlib import Path


# ---------------------------------------------------------------------------
# 1. Heterogeneous CPU topology detection (RK3588 4xA76 + 4xA55, etc.)
# ---------------------------------------------------------------------------
_BIG_ARM_PARTS = {
    0xD08, 0xD09, 0xD0A, 0xD0B, 0xD0C, 0xD0D, 0xD0E,  # A72..A78 / Neoverse
    0xD40, 0xD41, 0xD44, 0xD47, 0xD48, 0xD49, 0xD4A, 0xD4B,
    0xD4C, 0xD4D, 0xD4E, 0xD4F, 0xD80, 0xD81, 0xD82, 0xD84, 0xD85, 0xD87,
}
_LITTLE_ARM_PARTS = {0xD03, 0xD04, 0xD05, 0xD07, 0xD46}  # A53/A35/A55/A57/A510


def _count_physical_cores(cpus):
    """Count distinct physical cores among `cpus` via Linux topology/core_id."""
    cores = set()
    for cpu in cpus:
        cid_p = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/core_id")
        pid_p = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/physical_package_id")
        if cid_p.is_file():
            try:
                cid = cid_p.read_text().strip()
                pid = pid_p.read_text().strip() if pid_p.is_file() else "0"
                cores.add((pid, cid))
                continue
            except Exception:
                pass
        cores.add(("cpu", str(cpu)))
    return max(1, len(cores))


def detect_cpu_topology():
    try:
        allowed = sorted(os.sched_getaffinity(0))
    except Exception:
        allowed = list(range(os.cpu_count() or 1))
    if len(allowed) <= 1:
        return False, [], len(allowed), len(allowed)

    big_set = set()
    little_set = set()
    # Method 1: ARM64 MIDR_EL1 part number (exact silicon identification, e.g. A76=0xd0b, A55=0xd05)
    for cpu in allowed:
        midr_p = Path(f"/sys/devices/system/cpu/cpu{cpu}/regs/identification/midr_el1")
        if midr_p.is_file():
            try:
                val = int(midr_p.read_text().strip(), 16)
                part = (val >> 4) & 0xFFF
                if part in _BIG_ARM_PARTS:
                    big_set.add(cpu)
                elif part in _LITTLE_ARM_PARTS:
                    little_set.add(cpu)
            except Exception:
                pass

    if big_set and little_set:
        bigs = sorted(big_set)
        return True, bigs, _count_physical_cores(bigs), len(allowed)

    # Method 2: sysfs cpu_capacity (require >= 1.5x ratio across >= 2 distinct tiers)
    caps = {}
    for cpu in allowed:
        cap_p = Path(f"/sys/devices/system/cpu/cpu{cpu}/cpu_capacity")
        if cap_p.is_file():
            try:
                caps[cpu] = int(cap_p.read_text().strip())
            except Exception:
                pass
    if len(caps) == len(allowed):
        c_min = min(caps.values())
        c_max = max(caps.values())
        if c_min > 0 and c_max * 2 >= c_min * 3:
            thresh = (c_min + c_max) // 2
            bigs = sorted(c for c, v in caps.items() if v > thresh)
            littles = sorted(c for c, v in caps.items() if v <= thresh)
            if bigs and littles:
                return True, bigs, _count_physical_cores(bigs), len(allowed)

    return False, [], _count_physical_cores(allowed), len(allowed)


# ---------------------------------------------------------------------------
# 2. Fast Python3 + NumPy (no import numpy!) + PYTHON_INSTALL_DIR probe
# ---------------------------------------------------------------------------
def probe_python(install_prefix: str):
    v = sys.version_info
    inc = sysconfig.get_path("include") or ""
    soabi = sysconfig.get_config_var("SOABI") or ""
    libdir = sysconfig.get_config_var("LIBDIR") or ""
    libpl = sysconfig.get_config_var("LIBPL") or ""
    ma = sysconfig.get_config_var("MULTIARCH") or ""
    ldlib = sysconfig.get_config_var("LDLIBRARY") or ""
    dirs = [libdir, os.path.join(libdir, ma) if (libdir and ma) else "", libpl]
    cands = [os.path.join(d, ldlib) for d in dirs if d and ldlib]
    libp = next((p for p in cands if os.path.exists(p)), "")
    stdlib = sysconfig.get_path("stdlib") or ""
    stdarch = sysconfig.get_path("platstdlib") or ""
    sitelib = sysconfig.get_path("purelib") or ""
    sitearch = sysconfig.get_path("platlib") or ""

    # Compute PYTHON_INSTALL_DIR matching the active ROS distro's ament_cmake_python-extras.cmake
    # verbatim (Jazzy/Iron+ overrides scheme='posix_prefix' on Debian; Humble uses default purelib).
    use_posix_scheme = False
    for pfx in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not pfx:
            continue
        extras = Path(pfx) / "share" / "ament_cmake_python" / "cmake" / "ament_cmake_python-extras.cmake"
        if extras.is_file():
            try:
                if "deb_system" in extras.read_text(encoding="utf-8", errors="ignore"):
                    use_posix_scheme = True
            except Exception:
                pass
            break
    kwargs = {"vars": {"base": install_prefix}}
    if use_posix_scheme:
        schemes = sysconfig.get_scheme_names()
        if "deb_system" in schemes or "osx_framework_library" in schemes:
            kwargs["scheme"] = "posix_prefix"
        elif "rpm_prefix" in schemes:
            kwargs["scheme"] = "rpm_prefix"
    py_install_dir = os.path.relpath(
        sysconfig.get_path("purelib", **kwargs), start=install_prefix
    ).replace(os.sep, "/")

    # Fast NumPy discovery WITHOUT `import numpy` (saves ~60-80ms on x86, ~500ms on ARM)
    np_inc = ""
    np_ver = ""
    try:
        spec = importlib.util.find_spec("numpy")
        if spec and spec.submodule_search_locations:
            np_root = Path(list(spec.submodule_search_locations)[0])
            for sub in ("_core/include", "core/include"):
                cand = np_root / sub
                if (cand / "numpy" / "arrayobject.h").is_file():
                    np_inc = str(cand)
                    break
            ver_py = np_root / "version.py"
            if ver_py.is_file():
                m = re.search(r'^\s*(?:__version__|version)\s*=\s*["\']([^"\']+)["\']',
                              ver_py.read_text(encoding="utf-8", errors="ignore"), re.M)
                if m:
                    np_ver = m.group(1)
    except Exception:
        pass
    if not np_inc or not np_ver:
        try:
            import numpy  # fallback only if fast probe didn't find both
            np_inc = numpy.get_include()
            np_ver = numpy.__version__
        except Exception:
            np_inc = ""
            np_ver = ""

    return [
        f"{v.major}.{v.minor}.{v.micro}",
        str(v.major), str(v.minor), str(v.micro),
        inc, soabi, libp, libdir, stdlib, stdarch, sitelib, sitearch,
        np_inc, np_ver, py_install_dir,
    ]


# ---------------------------------------------------------------------------
# 3. package.xml -> ament_cmake_core/package.cmake (replaces parse_package_xml.py)
# ---------------------------------------------------------------------------
def _cmake_escape(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"').replace(";", "\\;")


def generate_package_cmake(pkg_xml_path: Path, out_cmake_path: Path) -> bool:
    try:
        tree = ET.parse(pkg_xml_path)
        root = tree.getroot()
        name = (root.findtext("name") or "").strip()
        version = (root.findtext("version") or "").strip()
        if not name or not version:
            return False

        maintainers = []
        for m in root.findall("maintainer"):
            m_name = (m.text or "").strip()
            m_email = (m.attrib.get("email") or "").strip()
            maintainers.append(f"{m_name} <{m_email}>" if m_email else m_name)

        def collect(tags):
            vals = []
            for child in root:
                if child.tag in tags:
                    # Only handle unconditional deps in fast path; fallback if condition attribute set
                    if "condition" in child.attrib:
                        raise ValueError("conditional dependency -> fallback")
                    txt = (child.text or "").strip()
                    if txt and txt not in vals:
                        vals.append(txt)
            return vals

        build_deps = collect({"build_depend", "depend"})
        buildtool_deps = collect({"buildtool_depend"})
        build_export_deps = collect({"build_export_depend", "depend"})
        buildtool_export_deps = collect({"buildtool_export_depend"})
        exec_deps = collect({"exec_depend", "depend"})
        test_deps = collect({"test_depend"})
        group_deps = collect({"group_depend"})
        member_groups = collect({"member_of_group"})

        dep_el = root.find("export/deprecated")
        deprecated = (dep_el.text or "").strip() if dep_el is not None else ""

        export_tags = []
        export_el = root.find("export")
        if export_el is not None:
            for ch in export_el:
                if ch.tag != "deprecated":
                    export_tags.append(ET.tostring(ch, encoding="unicode").strip())

        def fmt_list(vals):
            return " ".join(f'"{_cmake_escape(v)}"' for v in vals)

        lines = [
            f'set(_AMENT_PACKAGE_NAME "{_cmake_escape(name)}")',
            f'set({name}_VERSION "{_cmake_escape(version)}")',
            f'set({name}_MAINTAINER {fmt_list(maintainers)})',
            f'set({name}_BUILD_DEPENDS {fmt_list(build_deps)})',
            f'set({name}_BUILDTOOL_DEPENDS {fmt_list(buildtool_deps)})',
            f'set({name}_BUILD_EXPORT_DEPENDS {fmt_list(build_export_deps)})',
            f'set({name}_BUILDTOOL_EXPORT_DEPENDS {fmt_list(buildtool_export_deps)})',
            f'set({name}_EXEC_DEPENDS {fmt_list(exec_deps)})',
            f'set({name}_TEST_DEPENDS {fmt_list(test_deps)})',
            f'set({name}_GROUP_DEPENDS {fmt_list(group_deps)})',
            f'set({name}_MEMBER_OF_GROUPS {fmt_list(member_groups)})',
            f'set({name}_DEPRECATED "{_cmake_escape(deprecated)}")',
            f'set({name}_EXPORT_TAGS)',
        ]
        for tag in export_tags:
            lines.append(f'list(APPEND {name}_EXPORT_TAGS "{_cmake_escape(tag)}")')

        out_cmake_path.parent.mkdir(parents=True, exist_ok=True)
        content = "\n".join(lines) + "\n"
        if not out_cmake_path.is_file() or out_cmake_path.read_text(encoding="utf-8") != content:
            out_cmake_path.write_text(content, encoding="utf-8")
        return True
    except Exception:
        return False


# ---------------------------------------------------------------------------
# 4. Pure-Python .msg/.srv -> .idl Adapter (100% byte-identical to rosidl_adapter)
# ---------------------------------------------------------------------------
_ROS_TO_IDL_PRIMITIVE = {
    "bool": "boolean",
    "byte": "octet",
    "char": "uint8",
    "float32": "float",
    "float64": "double",
    "int8": "int8",
    "uint8": "uint8",
    "int16": "int16",
    "uint16": "uint16",
    "int32": "int32",
    "uint32": "uint32",
    "int64": "int64",
    "uint64": "uint64",
    "string": "string",
    "wstring": "wstring",
}


def _idl_escape_comment_line(line: str) -> str:
    return line.replace("\\", "\\\\").replace('"', '\\"')


def _format_verbatim(comments, indent: str):
    if not comments:
        return []
    out = [f'{indent}@verbatim (language="comment", text=']
    for idx, c in enumerate(comments):
        esc = _idl_escape_comment_line(c)
        if idx < len(comments) - 1:
            out.append(f'{indent}  "{esc}" "\\n"')
        else:
            out.append(f'{indent}  "{esc}")')
    return out


def _parse_msg_lines(pkg_name: str, raw_lines):
    """Parse ROS .msg body lines into (struct_comments, fields, includes, typedefs)."""
    struct_comments = []
    pending_comments = []
    seen_field = False
    fields = []
    includes = set()
    typedefs = []
    typedef_seen = set()

    for raw in raw_lines:
        stripped = raw.strip()
        if not stripped:
            if not seen_field and pending_comments:
                struct_comments.extend(pending_comments)
                pending_comments = []
            else:
                pending_comments = []
            continue
        if stripped.startswith("#"):
            c = stripped[1:].strip()
            pending_comments.append(c)
            continue

        # Split inline comment
        inline_comment = None
        if "#" in stripped:
            code_part, c_part = stripped.split("#", 1)
            code_part = code_part.strip()
            inline_comment = c_part.strip()
        else:
            code_part = stripped

        # Reject constants or default values -> fallback to upstream rosidl_adapter
        if "=" in code_part:
            raise ValueError("constant unsupported in fast adapter")
        tokens = code_part.split()
        if len(tokens) != 2:
            raise ValueError(f"default value or unusual line: {code_part}")
        type_tok, field_name = tokens

        if not seen_field:
            if pending_comments:
                struct_comments.extend(pending_comments)
                pending_comments = []
            seen_field = True
            field_comments = [inline_comment] if inline_comment is not None else []
        else:
            field_comments = list(pending_comments)
            pending_comments = []
            if inline_comment is not None:
                field_comments.append(inline_comment)

        # Reject bounded strings / bounded sequences -> fallback
        if "<=" in type_tok:
            raise ValueError(f"bounded type unsupported in fast adapter: {type_tok}")

        arr_size = None
        is_seq = False
        base_type = type_tok
        if type_tok.endswith("[]"):
            is_seq = True
            base_type = type_tok[:-2]
        else:
            m_arr = re.match(r"^(.+)\[(\d+)\]$", type_tok)
            if m_arr:
                base_type = m_arr.group(1)
                arr_size = int(m_arr.group(2))

        if base_type in _ROS_TO_IDL_PRIMITIVE:
            idl_base = _ROS_TO_IDL_PRIMITIVE[base_type]
            is_namespaced = False
            alias_base = idl_base
        else:
            if base_type == "Header":
                t_pkg, t_name = "std_msgs", "Header"
            elif "/" in base_type:
                t_pkg, t_name = base_type.split("/", 1)
            else:
                t_pkg, t_name = pkg_name, base_type
            includes.add(f"{t_pkg}/msg/{t_name}.idl")
            idl_base = f"{t_pkg}::msg::{t_name}"
            is_namespaced = True
            alias_base = f"{t_pkg}__msg__{t_name}"

        if is_seq:
            idl_type = f"sequence<{idl_base}>"
        elif arr_size is not None:
            if is_namespaced:
                td1 = f"typedef {idl_base} {alias_base};"
                if td1 not in typedef_seen:
                    typedef_seen.add(td1)
                    typedefs.append(td1)
                arr_alias = f"{alias_base}__{arr_size}"
                td2 = f"typedef {alias_base} {arr_alias}[{arr_size}];"
            else:
                arr_alias = f"{alias_base}__{arr_size}"
                td2 = f"typedef {idl_base} {arr_alias}[{arr_size}];"
            if td2 not in typedef_seen:
                typedef_seen.add(td2)
                typedefs.append(td2)
            idl_type = arr_alias
        else:
            idl_type = idl_base

        fields.append((field_comments, idl_type, field_name))

    if not fields:
        fields.append(([], "uint8", "structure_needs_at_least_one_member"))

    return struct_comments, fields, includes, typedefs


def _render_struct(struct_name: str, struct_comments, fields):
    out = []
    out.extend(_format_verbatim(struct_comments, "    "))
    out.append(f"    struct {struct_name} {{")
    for idx, (f_comments, idl_type, f_name) in enumerate(fields):
        if idx > 0:
            out.append("")
        out.extend(_format_verbatim(f_comments, "      "))
        out.append(f"      {idl_type} {f_name};")
    out.append("    };")
    return out


def adapt_interfaces_fast(pkg_name: str, src_dir: Path, rel_files, out_dir: Path, out_list_file: Path) -> bool:
    try:
        idl_tuples = []
        for rel in rel_files:
            rel_p = Path(rel)
            src_file = src_dir / rel_p
            if not src_file.is_file():
                return False
            raw_lines = src_file.read_text(encoding="utf-8").splitlines()
            stem = rel_p.stem
            if rel_p.suffix == ".msg":
                s_comments, fields, includes, typedefs = _parse_msg_lines(pkg_name, raw_lines)
                out_lines = [
                    "// generated from rosidl_adapter/resource/msg.idl.em",
                    f"// with input from {pkg_name}/{rel_p.as_posix()}",
                    "// generated code does not contain a copyright notice",
                    "",
                ]
                for inc in sorted(includes):
                    out_lines.append(f'#include "{inc}"')
                out_lines.append("")
                out_lines.append(f"module {pkg_name} {{")
                out_lines.append("  module msg {")
                for td in typedefs:
                    out_lines.append(f"    {td}")
                out_lines.extend(_render_struct(stem, s_comments, fields))
                out_lines.append("  };")
                out_lines.append("};")
                idl_rel = rel_p.with_suffix(".idl")
            elif rel_p.suffix == ".srv":
                sep_idx = [i for i, l in enumerate(raw_lines) if l.strip() == "---"]
                if len(sep_idx) != 1:
                    return False
                req_lines = raw_lines[:sep_idx[0]]
                resp_lines = raw_lines[sep_idx[0] + 1:]
                rc, rf, ri, rt = _parse_msg_lines(pkg_name, req_lines)
                sc, sf, si, st = _parse_msg_lines(pkg_name, resp_lines)
                includes = ri | si
                typedefs = list(rt)
                for td in st:
                    if td not in typedefs:
                        typedefs.append(td)
                out_lines = [
                    "// generated from rosidl_adapter/resource/srv.idl.em",
                    f"// with input from {pkg_name}/{rel_p.as_posix()}",
                    "// generated code does not contain a copyright notice",
                    "",
                ]
                for inc in sorted(includes):
                    out_lines.append(f'#include "{inc}"')
                out_lines.append("")
                out_lines.append(f"module {pkg_name} {{")
                out_lines.append("  module srv {")
                for td in typedefs:
                    out_lines.append(f"    {td}")
                out_lines.extend(_render_struct(f"{stem}_Request", rc, rf))
                out_lines.extend(_render_struct(f"{stem}_Response", sc, sf))
                out_lines.append("  };")
                out_lines.append("};")
                idl_rel = rel_p.with_suffix(".idl")
            else:
                return False

            dst = out_dir / idl_rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            content = "\n".join(out_lines) + "\n"
            if not dst.is_file() or dst.read_text(encoding="utf-8") != content:
                dst.write_text(content, encoding="utf-8")
            idl_tuples.append(f"{out_dir}:{idl_rel.as_posix()}")

        out_list_file.parent.mkdir(parents=True, exist_ok=True)
        list_content = "\n".join(idl_tuples) + "\n"
        if not out_list_file.is_file() or out_list_file.read_text(encoding="utf-8") != list_content:
            out_list_file.write_text(list_content, encoding="utf-8")
        return True
    except Exception:
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--package-name", required=True)
    ap.add_argument("--source-dir", required=True)
    ap.add_argument("--binary-dir", required=True)
    ap.add_argument("--install-prefix", required=True)
    ap.add_argument("--interfaces", nargs="*", default=[])
    args = ap.parse_args()

    src_dir = Path(args.source_dir)
    bin_dir = Path(args.binary_dir)

    py_fields = probe_python(args.install_prefix)
    is_hetero, big_cpus, phys_big_count, eff_cpus = detect_cpu_topology()
    pkg_ok = generate_package_cmake(
        src_dir / "package.xml",
        bin_dir / "ament_cmake_core" / "package.cmake",
    )
    idl_ok = False
    if args.interfaces:
        idl_ok = adapt_interfaces_fast(
            args.package_name,
            src_dir,
            args.interfaces,
            bin_dir / "rosidl_adapter" / args.package_name,
            bin_dir / "rosidl_adapter" / f"{args.package_name}.idls",
        )

    out = py_fields + [
        "1" if is_hetero else "0",
        ",".join(str(c) for c in big_cpus) if big_cpus else "NONE",
        str(phys_big_count),
        str(eff_cpus),
        "1" if pkg_ok else "0",
        "1" if idl_ok else "0",
    ]
    print(";".join(out))


if __name__ == "__main__":
    main()
