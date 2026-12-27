#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build the static libraries of TurnipMetal, the Metal driver, that come from Mesa.

driver/libadreno.a       userland/metal/backend over Turnip without its shader compiler, and every vk* function that implements; needs -lz
compiler/libturnip.a     Turnip with its shader compiler and no kernel backend: tu_compiler.h and NIR
{driver,compiler}/flags  the options to compile against each

Both come from one source tree, since compiled shaders are Turnip's structures as they lie in memory.
"""
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import tomllib

REPO = Path(__file__).resolve().parents[2]
PIN = tomllib.loads((REPO / 'pins/mesa.lock.toml').read_text())['source']
METAL = REPO / 'userland/metal'
ROOT = Path('/build/metal-backend')
LLVM = Path('/usr/lib/llvm-21/bin')
LINKER = '/opt/apple-toolchain/bin/aarch64-apple-darwin-ld'
OPTIONS = ('gallium-drivers= vulkan-drivers=freedreno platforms= glx=disabled egl=disabled gbm=disabled opengl=false gles1=disabled '
           'gles2=disabled llvm=disabled shared-glapi=disabled xmlconfig=disabled shader-cache=disabled tools= build-tests=false '
           'video-codecs= vulkan-layers= libunwind=disabled lmsensors=disabled valgrind=disabled expat=disabled zstd=disabled '
           'display-info=disabled xlib-lease=disabled default_library=static').split()
LIBRARY = 'src/freedreno/vulkan/libvulkan_freedreno.a'
# The generated tables that name every function a driver might have.
TABLES = ('tu_entrypoints.cc', 'vk_common_entrypoints.c', 'vk_cmd_enqueue_entrypoints.c', 'wsi_common_entrypoints.c')
GENERATION = '<A8XX>'


def run(*args, **kwargs):
    return subprocess.run([str(a) for a in args], check=True, **kwargs)


def output_of(*args, **kwargs):
    return run(*args, stdout=subprocess.PIPE, text=True, **kwargs).stdout


def mirror(sources, target):
    """Make TARGET hold exactly SOURCES, {name: file}, touching only what differs: ninja goes by the time of a change."""
    for stale in {p for p in target.rglob('*') if p.is_file() or p.is_symlink()} - {target / name for name in sources}:
        stale.unlink()
    for name, source in sources.items():
        copy = target / name
        if not copy.is_file() or copy.read_bytes() != source.read_bytes():
            copy.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, copy)
            os.utime(copy)


def prepare(store, tree):
    """The pinned Mesa from the git repository STORE, with this project's patches and sources."""
    series = METAL / 'mesa/series'
    patches = [series.parent / line for line in series.read_text().split('\n') if line and not line.startswith('#')]
    stamp, wanted = tree.with_name(tree.name + '.series'), PIN['commit'] + ''.join(p.read_text() for p in patches)
    if not stamp.is_file() or stamp.read_text() != wanted:
        with tempfile.TemporaryDirectory(dir=tree.parent) as fresh:
            fresh = Path(fresh)
            with subprocess.Popen(['git', '-C', store, 'archive', PIN['commit']], stdout=subprocess.PIPE) as archive:
                run('tar', '-x', '-C', fresh, stdin=archive.stdout)
            if archive.returncode:
                sys.exit(f'{store} has no Mesa {PIN["commit"]}')
            for patch in patches:
                run('patch', '--batch', '--forward', '--fuzz=0', '-s', '-p1', '-d', fresh, '-i', patch)
            mirror({p.relative_to(fresh): p for p in fresh.rglob('*') if p.is_file()}, tree)
        stamp.write_text(wanted)
    mirror({Path('shader_abi.h'): METAL / 'shader_abi.h', Path('nir_commands.h'): METAL / 'nir_commands.h',
            Path('backend/gpu_abi.h'): REPO / 'drivers/soc/gpu/Sm8750Gpu/gpu_abi.h',
            **{Path('backend', file.name): file for file in (METAL / 'backend').iterdir()}}, tree / 'src/freedreno/vulkan/darwin')


class Symbols:
    """What a set of objects defines, and which of Mesa's names that is."""

    def __init__(self, names):
        self.by_function = {}
        for name in names:
            mangled = re.match(r'_Z(\d+)(.*)', name)
            function = mangled[2][:int(mangled[1])] if mangled else name
            self.by_function.setdefault(function, set()).add(name)

    def has(self, function, variant):
        """A function, or with VARIANT, such as <A8XX>, that instance of a template."""
        start = f'_Z{len(function)}{function}'
        instance = f'{start}IL4chip{variant[2]}E' if variant else None
        return any(name.startswith(instance) if instance else name == function or not name.startswith(start + 'I')
                   for name in self.by_function.get(function, ()))


class Build:
    """A Meson build of the tree, and the archives made from its objects."""

    def __init__(self, tree, directory, options, cross=None, jobs='6'):
        self.tree, self.directory = tree, directory
        self.nm, self.ar, self.prefix = (LLVM / 'llvm-nm', LLVM / 'llvm-ar', '_') if cross else ('nm', 'ar', '')
        stamp = directory / '.options'
        wanted = '\n'.join([os.environ.get('TOOLCHAIN', ''), *OPTIONS, *options, cross.read_text() if cross else ''])
        if not stamp.is_file() or stamp.read_text() != wanted:
            shutil.rmtree(directory, ignore_errors=True)
            run('meson', 'setup', '--wrap-mode=nodownload', directory, tree, *(['--cross-file', cross] if cross else []),
                *('-D' + option for option in [*OPTIONS, *options]))
            stamp.write_text(wanted)
        run('ninja', '-C', directory, '-j' + jobs, LIBRARY)
        self.commands = {}
        for entry in json.loads((directory / 'compile_commands.json').read_text()):
            self.commands.setdefault(Path(entry['file']).name, entry)

    def symbols(self, which, *files):
        text = output_of(self.nm, which, '--format=posix', *files, cwd=self.directory, stderr=subprocess.DEVNULL)
        return {line.split()[0].removeprefix(self.prefix) for line in text.split('\n') if line and not line.endswith(':')}

    def compile(self, source, like, output, *options):
        """Compile SOURCE the way Mesa compiles its file LIKE."""
        command = shlex.split(self.commands[like]['command'])
        for option, value in (('-o', output), ('-MF', output.with_suffix('.d')), ('-MQ', output), ('-c', source)):
            command[command.index(option) + 1] = value
        run(*command, *options, cwd=self.directory)
        return output

    def flags(self):
        """What a source that includes Turnip's headers needs. As system headers they are not held to that source's warnings."""
        command = shlex.split(self.commands['tu_shader.cc']['command'])
        return ''.join(f'-isystem{(self.directory / a[2:]).resolve()}\n' if a.startswith('-I') else f'{a}\n'
                       for a in command if a.startswith(('-I', '-D')))

    def archive(self, target, vulkan):
        """The library with all it links, in which every function that is named exists.

        Mesa's tables name each function of the API, weakly, and are null where nothing defines it. ld64 has no null for a name within one
        image, and through dyld each process would look up those thousands of names. So the tables are written again with what there is.
        """
        shutil.rmtree(target.parent, ignore_errors=True)
        generated = target.parent / 'generated'
        generated.mkdir(parents=True)
        # Meson gives an installed static library the objects of those it links.
        objects = [Path(line.strip()) for line in output_of('ninja', '-C', self.directory, '-t', 'query', LIBRARY).split('\n')
                   if line.endswith('.o')]
        tables = [o for o in objects if o.name.removesuffix('.o').endswith(TABLES)]
        rest = [self.directory / o for o in objects if o not in tables]
        defined = Symbols(self.symbols('--defined-only', *rest))

        made = []
        for table in TABLES:
            text = (self.directory / self.commands[table]['file']).read_text()
            text = re.sub(r'\.(\w+) = (\w+)(<A\dXX>)?,', lambda m: m[0] if defined.has(m[2], m[3]) else f'.{m[1]} = NULL,', text)
            (generated / table).write_text(text)
            made.append(self.compile(generated / table, table, generated / (table + '.o')))
        if vulkan:
            made.append(self.vulkan(defined, generated / 'vulkan.cc'))
        run(self.ar, 'rcs', target, *rest, *made)
        return target

    def vulkan(self, defined, source):
        """vk* for each device and physical device function, straight to its implementation."""
        sys.path.insert(0, str(self.tree / 'src/vulkan/util'))
        from vk_entrypoints import get_entrypoints_from_xml
        lines = ['#include "tu_common.h"', '#include "vk_common_entrypoints.h"', 'extern "C" {']
        for entry in get_entrypoints_from_xml([str(self.tree / 'src/vulkan/registry/vk.xml')], False):
            if entry.alias or entry.guard or not (entry.is_device_entrypoint() or entry.is_physical_device_entrypoint()):
                continue
            names = [entry.name, *(alias.name for alias in entry.aliases)]
            for function, variant in [(f'{prefix}_{name}', variant) for prefix, variant in (('tu', GENERATION), ('tu', ''), ('vk_common', ''))
                                      for name in names]:
                if defined.has(function, variant):
                    lines.append(f'VKAPI_ATTR {entry.return_type} VKAPI_CALL vk{entry.name}({entry.decl_params()}) '
                                 f'{{ return {function}{variant}({entry.call_params()}); }}')
                    break
        source.write_text('\n'.join([*lines, '}', '']))
        return self.compile(source, 'tu_entrypoints.cc', source.with_suffix('.o'))


def darwin_cross(output, sdk):
    flags = ['-target', 'arm64e-apple-macos14.0', '-isysroot', str(sdk), '-fstack-protector-strong']
    cross = output / 'darwin.cross'
    cross.write_text('[binaries]\n' +
                     ''.join(f"{key} = ['/usr/bin/ccache', '{LLVM / tool}']\n" for key, tool in
                             [('c', 'clang'), ('cpp', 'clang++'), ('objc', 'clang')]) +
                     f"ar = '{LLVM / 'llvm-ar'}'\npkg-config = '/usr/bin/false'\n"
                     "[host_machine]\nsystem = 'darwin'\ncpu_family = 'aarch64'\ncpu = 'arm64'\nendian = 'little'\n"
                     '[properties]\nneeds_exe_wrapper = true\n[built-in options]\n' +
                     ''.join(f'{key}_args = {flags!r}\n{key}_link_args = {[*flags, "--ld-path=" + LINKER]!r}\n'
                             for key in ('c', 'cpp', 'objc')))
    return cross


def builtin_shaders(compiler, library, output, sanitize=False):
    """Compiled at build time by the compiler that goes into the plug-in, for the one GPU there is."""
    program, header = output / 'builtin-shaders', output / 'builtin_shaders.h'
    source = compiler.tree / 'src/freedreno/vulkan/darwin/backend/builtin_shaders.cc'
    # Builders leak short-lived device stubs at exit, so check only undefined behaviour here.
    extra = ('-fsanitize=undefined', '-fno-sanitize-recover=all') if sanitize else ()
    run('c++', *extra, compiler.compile(source, 'tu_shader.cc', output / 'builtin-shaders.o', '-std=c++20', *extra), library, '-lz', '-lm', '-ldl', '-lpthread', '-o', program)
    text = output_of(program)
    if not header.is_file() or header.read_text() != text:
        header.write_text(text)
    return header


def build(tree, output, sdk=None, host_includes=None, jobs='6', driver_options=()):
    """For arm64e macOS with an SDK, else for this machine, where HOST_INCLUDES stands in for IOKit and Mach. Returns the host's compiler and
    the driver."""
    output.mkdir(parents=True, exist_ok=True)
    release = ['buildtype=release', 'b_ndebug=true']
    checked = ['buildtype=debugoptimized']
    without_kernel = 'freedreno-kmds=wsl'              # the one that adds nothing to Turnip
    host = Build(tree, output / 'build-host-compiler', [without_kernel, *checked], jobs=jobs)
    host_library = host.archive(output / 'host-compiler/libturnip.a', vulkan=False)
    sanitize = any(o.startswith('b_sanitize=') and 'undefined' in o.split('=', 1)[1].split(',') for o in driver_options)
    driver_options = [*driver_options, 'freedreno-kmds=darwin', f'turnip-builtin-shaders={builtin_shaders(host, host_library, output, sanitize=sanitize)}']
    if sdk:
        cross = darwin_cross(output, sdk)
        compiler = Build(tree, output / 'build-compiler', [without_kernel, *release], cross, jobs)
        compiler.archive(output / 'compiler/libturnip.a', vulkan=False)
        (output / 'compiler/flags').write_text(compiler.flags())
        driver = Build(tree, output / 'build-driver', [*driver_options, *release], cross, jobs)
    else:
        driver = Build(tree, output / 'build-driver', [*driver_options, *checked, f'cpp_args=-I{host_includes}'], jobs=jobs)
    driver.archive(output / 'driver/libadreno.a', vulkan=True)
    (output / 'driver/flags').write_text(f'-isystem{tree / "include"}\n')
    return host, driver


def main():
    """In the build container, on the tree that tools/build prepared."""
    # Without them Meson takes sccache for this machine's compilers, whose cache no other build shares.
    os.environ.update({name + machine: 'ccache ' + tool for name, tool in (('CC', 'cc'), ('CXX', 'c++')) for machine in ('', '_FOR_BUILD')})
    build(ROOT / 'mesa', ROOT, sdk=Path(os.environ['MACOS_SDK']), jobs=os.environ.get('JOBS', '6'))


if __name__ == '__main__':
    main()
