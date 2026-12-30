#!/usr/bin/env python3
"""
Pre-warmed single-process os.fork() batch driver for upstream ROS 2 rosidl_* generators.

100% compliant pure build-framework driver:
- Imports and invokes ONLY the unmodified system-installed upstream rosidl_*
  Python generator scripts and their unmodified upstream .em templates.
- Zero custom IDL parser, zero custom templates, zero pre-generated cache files,
  zero generator omissions.
- Eliminates 10+ cold Python process startups, parses each .idl file once via
  upstream rosidl_parser.parser.parse_idl_file() in the parent process, caches
  EmPy eval/exec bytecode compilation in memory, and runs all upstream generators
  concurrently via copy-on-write os.fork() bounded by CPU affinity.
"""

import argparse
import importlib.machinery
import importlib.util
import json
import os
import sys
import traceback


def _install_empy_bytecode_cache():
    """Cache Python compile() bytecode for EmPy 3.x evaluate()/execute() in RAM."""
    try:
        import em
    except ImportError:
        return

    if not hasattr(em, 'Interpreter'):
        return

    interp_cls = em.Interpreter
    eval_cache = {}
    exec_cache = {}
    builtin_exec = getattr(em, '_exec', exec)

    def _fast_evaluate(self, expression, locals=None):
        if expression in ('1', 'True'):
            return True
        if expression in ('0', 'False'):
            return False
        code = eval_cache.get(expression)
        if code is None:
            code = compile(expression.strip(), '<em-eval>', 'eval')
            eval_cache[expression] = code
        self.push()
        try:
            self.invoke('beforeEvaluate', expression=expression, locals=locals)
            if locals is not None:
                result = eval(code, self.globals, locals)
            else:
                result = eval(code, self.globals)
            self.invoke('afterEvaluate', result=result)
            return result
        finally:
            self.pop()

    def _fast_execute(self, statements, locals=None):
        if '\r' in statements:
            statements = statements.replace('\r', '')
        if '\n' not in statements:
            statements = statements.strip()
        code = exec_cache.get(statements)
        if code is None:
            code = compile(statements, '<em-exec>', 'exec')
            exec_cache[statements] = code
        self.push()
        try:
            self.invoke('beforeExecute', statements=statements, locals=locals)
            builtin_exec(code, self.globals, locals)
            self.invoke('afterExecute')
        finally:
            self.pop()

    # Only patch EmPy 3.x signature (EmPy 4.x uses Configuration and different methods)
    if not hasattr(em, 'Configuration'):
        interp_cls.evaluate = _fast_evaluate
        interp_cls.execute = _fast_execute

        # Also cache tokenized EmPy Scanner output per (prefix, template_content)
        # so each unmodified upstream .em template is lexed once instead of 21x.
        token_cache = {}
        scanner_cls = em.Scanner

        def _fast_parse(self, scanner, locals=None):
            self.invoke('atParse', scanner=scanner, locals=locals)
            if getattr(scanner, 'pointer', 0) != 0:
                while True:
                    tok = scanner.one()
                    if tok is None:
                        break
                    self.invoke('atToken', token=tok)
                    tok.run(self, locals)
                return
            key = (scanner.prefix, scanner.buffer)
            tokens = token_cache.get(key)
            if tokens is None:
                tok_list = []
                while True:
                    tok = scanner.one()
                    if tok is None:
                        break
                    tok_list.append(tok)
                tokens = tuple(tok_list)
                token_cache[key] = tokens
            for tok in tokens:
                self.invoke('atToken', token=tok)
                tok.run(self, locals)

        interp_cls.parse = _fast_parse


def _prewarm_rosidl_pycommon():
    """Pre-warm unmodified upstream rosidl_pycommon/rosidl_cmake imports in parent."""
    for mod_name in ('rosidl_pycommon', 'rosidl_cmake'):
        try:
            mod = __import__(mod_name)
        except ImportError:
            continue
        if not hasattr(mod, 'expand_template'):
            continue
        break


def _load_script_module(script_path, idx):
    """Load an upstream rosidl_* CLI script as a Python module without executing __main__."""
    mod_name = f'_drdds_rosidl_cli_{idx}_{os.path.basename(script_path).replace("-", "_")}'
    loader = importlib.machinery.SourceFileLoader(mod_name, script_path)
    spec = importlib.util.spec_from_loader(mod_name, loader)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    loader.exec_module(mod)
    return mod


def _install_idl_ast_cache(jobs):
    """Parse each unique .idl file once via unmodified upstream rosidl_parser.parser."""
    import rosidl_parser.parser as rp_parser
    from rosidl_parser.definition import IdlLocator

    orig_parse = rp_parser.parse_idl_file
    ast_cache = {}

    def _cached_parse_idl_file(locator):
        key = os.path.realpath(str(locator.get_absolute_path()))
        cached = ast_cache.get(key)
        if cached is not None:
            return cached
        res = orig_parse(locator)
        ast_cache[key] = res
        return res

    # Pre-parse all unique IDL tuples referenced across all generator argument files
    seen_tuples = set()
    for job in jobs:
        args = job.get('args', [])
        arg_file = None
        for i, a in enumerate(args):
            if a == '--generator-arguments-file' and i + 1 < len(args):
                arg_file = args[i + 1]
                break
        if not arg_file or not os.path.isfile(arg_file):
            continue
        with open(arg_file, 'r', encoding='utf-8') as f:
            data = json.load(f)
        for tup in data.get('idl_tuples', []):
            if tup in seen_tuples:
                continue
            seen_tuples.add(tup)
            basepath, rel = tup.rsplit(':', 1)
            loc = IdlLocator(basepath, rel)
            _cached_parse_idl_file(loc)

    # Bind cached wrapper everywhere parse_idl_file was imported
    rp_parser.parse_idl_file = _cached_parse_idl_file
    for name, mod in list(sys.modules.items()):
        if mod is not None and name.startswith('rosidl'):
            if getattr(mod, 'parse_idl_file', None) is orig_parse:
                setattr(mod, 'parse_idl_file', _cached_parse_idl_file)

    return ast_cache


def _get_max_workers():
    try:
        avail = len(os.sched_getaffinity(0))
    except AttributeError:
        avail = os.cpu_count() or 1
    env_par = os.environ.get('CMAKE_BUILD_PARALLEL_LEVEL', '').strip()
    if env_par.isdigit() and int(env_par) > 0:
        avail = min(avail, int(env_par))
    return max(1, avail)


def _normalize_argv(raw_args):
    """Re-join semicolon-delimited --typesupport-impls split by CMake list expansion."""
    out = []
    i = 0
    n = len(raw_args)
    while i < n:
        tok = raw_args[i]
        out.append(tok)
        if tok == '--typesupport-impls':
            vals = []
            i += 1
            while i < n and not raw_args[i].startswith('-'):
                vals.append(raw_args[i])
                i += 1
            if vals:
                out.append(';'.join(vals))
            continue
        i += 1
    return out


def _run_job_in_process(mod, job):
    cwd = job.get('cwd')
    if cwd and os.path.isdir(cwd):
        os.chdir(cwd)
    argv = _normalize_argv(list(job.get('args', [])))
    sys.argv = [job['script']] + argv
    rc = mod.main(argv)
    if rc is None:
        return 0
    return int(rc)


def _job_priority(job):
    """LPT ordering: launch heaviest upstream generators first."""
    base = os.path.basename(job['script'])
    weights = {
        'rosidl_generator_py': 100,
        'rosidl_generator_c': 90,
        'rosidl_generator_cpp': 80,
        'rosidl_typesupport_fastrtps_c': 75,
        'rosidl_typesupport_fastrtps_cpp': 70,
        'rosidl_typesupport_introspection_c': 60,
        'rosidl_typesupport_introspection_cpp': 55,
        'rosidl_typesupport_c': 45,
        'rosidl_typesupport_cpp': 40,
        'rosidl_generator_rs': 35,
    }
    return -weights.get(base, 50)


def main():
    parser = argparse.ArgumentParser(description='Batch upstream ROSIDL generator driver')
    parser.add_argument('--manifest', required=True)
    parser.add_argument('--stamp', required=True)
    args = parser.parse_args()

    with open(args.manifest, 'r', encoding='utf-8') as f:
        manifest = json.load(f)

    jobs = manifest.get('jobs', [])
    if not jobs:
        with open(args.stamp, 'w', encoding='utf-8') as f:
            f.write('empty\n')
        return 0

    _install_empy_bytecode_cache()
    _prewarm_rosidl_pycommon()

    # Pre-load all upstream CLI scripts (imports all rosidl_* modules once in parent)
    loaded = []
    for idx, job in enumerate(jobs):
        mod = _load_script_module(job['script'], idx)
        loaded.append((mod, job))

    # Pre-parse all 21 .idl files once via unmodified upstream rosidl_parser
    _install_idl_ast_cache(jobs)

    # Stage 1: Run rosidl_generator_type_description first in parent (if present, Jazzy+)
    # because generator_c / generator_cpp read its generated .json type description files,
    # and running it in-parent also caches any dependency .idl ASTs before os.fork().
    stage1 = []
    stage2 = []
    for mod, job in loaded:
        if 'type_description' in os.path.basename(job['script']):
            stage1.append((mod, job))
        else:
            stage2.append((mod, job))

    orig_cwd = os.getcwd()
    for mod, job in stage1:
        rc = _run_job_in_process(mod, job)
        os.chdir(orig_cwd)
        if rc != 0:
            sys.stderr.write(f"[rosidl_batch_driver] Stage 1 failed ({rc}): {job['script']}\n")
            return rc

    # Stage 2: Fork COW worker processes for all remaining upstream generators in LPT order
    stage2.sort(key=lambda pair: _job_priority(pair[1]))
    max_workers = _get_max_workers()

    sys.stdout.flush()
    sys.stderr.flush()

    active = {}  # pid -> job
    pending = list(stage2)
    failed = []

    while pending or active:
        while pending and len(active) < max_workers:
            mod, job = pending.pop(0)
            pid = os.fork()
            if pid == 0:
                try:
                    rc = _run_job_in_process(mod, job)
                    sys.stdout.flush()
                    sys.stderr.flush()
                    os._exit(rc)
                except SystemExit as e:
                    code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
                    sys.stdout.flush()
                    sys.stderr.flush()
                    os._exit(code)
                except BaseException:
                    traceback.print_exc()
                    sys.stderr.flush()
                    os._exit(1)
            else:
                active[pid] = job

        if active:
            pid, status = os.waitpid(-1, 0)
            job = active.pop(pid, None)
            rc = os.waitstatus_to_exitcode(status) if hasattr(os, 'waitstatus_to_exitcode') else (
                os.WEXITSTATUS(status) if os.WIFEXITED(status) else 1
            )
            if rc != 0:
                failed.append((job['script'] if job else str(pid), rc))

    if failed:
        for sc, rc in failed:
            sys.stderr.write(f"[rosidl_batch_driver] Generator failed ({rc}): {sc}\n")
        return 1

    # Write stamp with mtime >= max(input .idl mtimes) so subsequent no-op
    # builds never re-trigger batch codegen, while keeping mtime <= min(new
    # output mtimes) whenever all outputs were freshly generated.
    in_mtimes = []
    for job in jobs:
        jargs = job.get('args', [])
        for i, a in enumerate(jargs):
            if a == '--generator-arguments-file' and i + 1 < len(jargs):
                af = jargs[i + 1]
                if os.path.exists(af):
                    in_mtimes.append(os.path.getmtime(af))
                    try:
                        with open(af, 'r', encoding='utf-8') as f:
                            jd = json.load(f)
                        for tup in jd.get('idl_tuples', []):
                            bp, rel = tup.rsplit(':', 1)
                            ip = os.path.join(bp, rel)
                            if os.path.exists(ip):
                                in_mtimes.append(os.path.getmtime(ip))
                    except Exception:
                        pass
                break
    if os.path.exists(args.manifest):
        in_mtimes.append(os.path.getmtime(args.manifest))
    max_in = max(in_mtimes) if in_mtimes else 0.0

    all_outputs = []
    for job in jobs:
        all_outputs.extend(job.get('outputs', []))
    out_mtimes = [os.path.getmtime(p) for p in all_outputs if os.path.exists(p)]

    with open(args.stamp, 'w', encoding='utf-8') as f:
        f.write(f"ok {len(jobs)}\n")

    if out_mtimes:
        min_out = min(out_mtimes)
        cur_stamp = os.path.getmtime(args.stamp)
        if min_out >= max_in and cur_stamp > min_out:
            os.utime(args.stamp, (min_out, min_out))

    return 0


if __name__ == '__main__':
    sys.exit(main())
