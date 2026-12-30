"""RB-ENV-001 offline DEV build orchestration. Linux/WSL; never accesses hardware."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
NATIVE = platform.system() == 'Windows'
DEV = ROOT / '.dev' / 'native' if NATIVE else ROOT / '.dev'
LOCK = json.loads((ROOT / 'tools/dev-environment.lock.json').read_text())
CLI = DEV / ('bin/arduino-cli.exe' if NATIVE else 'bin/arduino-cli')
HOST_BIN = DEV / 'host' / Path(LOCK['windows_host']['archive']).stem / 'bin'
ENV = dict(os.environ, ARDUINO_DIRECTORIES_DATA=str(DEV / 'arduino/data'),
           ARDUINO_DIRECTORIES_DOWNLOADS=str(DEV / 'arduino/downloads'),
           ARDUINO_DIRECTORIES_USER=str(DEV / 'arduino/user'))
if NATIVE and HOST_BIN.is_dir():
    ENV['PATH'] = str(HOST_BIN) + os.pathsep + ENV.get('PATH', '')


def run(args, **kwargs):
    return subprocess.run([str(x) for x in args], check=True, env=ENV,
                          text=True, encoding='utf-8', errors='replace', **kwargs)


def capture(args):
    return run(args, stdout=subprocess.PIPE).stdout.strip()


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2) + '\n')


def arduino(*args):
    return capture([CLI, *args])


def configure_native_host():
    config = HOST_BIN / 'x86_64-w64-windows-gnu.cfg'
    marker = '# RB-ENV-001 host byte-stream compatibility'
    contents = config.read_text().split(marker)[0].rstrip()
    header = (ROOT / 'tools/windows_host_stdio.h').as_posix()
    config.write_text(contents + f'\n{marker}\n-include\n"{header}"\n')


def setup_host():
    if not NATIVE:
        raise RuntimeError('Use setup to install the Linux host compiler')
    pin = LOCK['windows_host']
    destination = DEV / 'host'
    destination.mkdir(parents=True, exist_ok=True)
    if not (HOST_BIN / 'g++.exe').is_file():
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp) / pin['archive']
            url = f"https://github.com/mstorsjo/llvm-mingw/releases/download/{pin['release']}/{pin['archive']}"
            urllib.request.urlretrieve(url, archive)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != pin['sha256']:
                raise RuntimeError('Native host compiler SHA-256 mismatch')
            with zipfile.ZipFile(archive) as package:
                package.extractall(destination)
    ENV['PATH'] = str(HOST_BIN) + os.pathsep + os.environ.get('PATH', '')
    configure_native_host()
    print(capture([HOST_BIN / 'g++.exe', '--version']), flush=True)
    sanitizer_probe()
    print('PASS native C++17 and ASan/UBSan runtime probes', flush=True)


def setup():
    if not NATIVE and (platform.system() != 'Linux' or platform.machine() != 'x86_64'):
        raise RuntimeError('This pinned local execution environment requires x86_64 Linux/WSL2.')
    missing = [x for x in ('g++', 'git', 'curl', 'unzip') if not shutil.which(x)]
    if missing and not NATIVE:
        prefix = [] if os.geteuid() == 0 else ['sudo']
        run([*prefix, 'apt-get', 'update'])
        run([*prefix, 'apt-get', 'install', '-y', 'g++', 'git', 'curl',
             'unzip', 'ca-certificates', 'python3'])
    CLI.parent.mkdir(parents=True, exist_ok=True)
    if not CLI.exists():
        version = LOCK['arduino_cli']
        base = f'https://downloads.arduino.cc/arduino-cli/'
        archive = f'arduino-cli_{version}_Windows_64bit.zip' if NATIVE else f'arduino-cli_{version}_Linux_64bit.tar.gz'
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / archive
            urllib.request.urlretrieve(base + archive, path)
            checksum_url = f'https://github.com/arduino/arduino-cli/releases/download/v{version}/{version}-checksums.txt'
            checksums = urllib.request.urlopen(checksum_url).read().decode()
            expected = next(line.split()[0] for line in checksums.splitlines() if line.split()[-1] == archive)
            if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
                raise RuntimeError('Arduino CLI download checksum mismatch')
            if NATIVE:
                with zipfile.ZipFile(path) as archive_file:
                    CLI.write_bytes(archive_file.read('arduino-cli.exe'))
            else:
                with tarfile.open(path) as tar:
                    member = tar.getmember('arduino-cli')
                    CLI.write_bytes(tar.extractfile(member).read())
            CLI.chmod(0o755)
    if json.loads(arduino('version', '--format', 'json'))['VersionString'] != LOCK['arduino_cli']:
        raise RuntimeError('Existing local CLI differs from pin; refusing substitution')
    print(arduino('core', 'update-index'), flush=True)
    print(arduino('core', 'install', 'arduino:avr@' + LOCK['avr_core']), flush=True)
    print(arduino('lib', 'update-index'), flush=True)
    print(arduino('lib', 'install', *[f'{k}@{v}' for k, v in LOCK['libraries'].items()]), flush=True)
    verify()


def verify(require_host=False):
    if not CLI.is_file():
        raise RuntimeError('Run Setup-DevEnvironment.ps1 first')
    version = json.loads(arduino('version', '--format', 'json'))
    if version['VersionString'] != LOCK['arduino_cli']:
        raise RuntimeError('Arduino CLI version does not match pin')
    core = DEV / 'arduino/data/packages/arduino/hardware/avr' / LOCK['avr_core']
    gcc = DEV / 'arduino/data/packages/arduino/tools/avr-gcc' / LOCK['avr_gcc'] / ('bin/avr-g++.exe' if NATIVE else 'bin/avr-g++')
    if not core.is_dir() or not gcc.is_file():
        raise RuntimeError('Pinned AVR core/compiler missing')
    for lib, expected in LOCK['libraries'].items():
        props = (DEV / 'arduino/user/libraries' / lib / 'library.properties').read_text()
        if not re.search(r'^version=' + re.escape(expected) + r'\s*$', props, re.M):
            raise RuntimeError(f'{lib} does not match pin {expected}')
    sketch = (ROOT / 'ReBrewie/ReBrewie.ino').read_text()
    if not re.search(r'^\s*#include "B20Plus.h"', sketch, re.M) or re.search(r'^\s*#include "B20.h"', sketch, re.M):
        raise RuntimeError('B20+ configuration is not exclusively selected')
    run(['git', 'merge-base', '--is-ancestor', LOCK['upstream_ancestor'], 'HEAD'])
    cores = json.loads(arduino('core', 'list', '--format', 'json'))
    installed = [p for p in cores.get('platforms', []) if p['id'] == 'arduino:avr']
    if cores.get('warnings') or len(installed) != 1 or installed[0]['installed_version'] != LOCK['avr_core']:
        raise RuntimeError('Arduino CLI cannot resolve the pinned core: ' + json.dumps(cores))
    # A positive and negative probe prove the runtime detects both defect classes.
    host_available = not NATIVE or HOST_BIN.is_dir()
    if require_host and not host_available:
        raise RuntimeError('Native host compiler missing; run Setup-DevEnvironment.ps1 -Native')
    if NATIVE and host_available:
        configure_native_host()
    if host_available:
        sanitizer_probe()
    manifest = dict(pins=LOCK, cli=version, host=platform.platform(),
                    python=sys.version.split()[0], host_compiler=capture([HOST_BIN / 'g++.exe' if NATIVE else 'g++', '--version']).splitlines()[0] if host_available else 'Use setup-host or WSL for host regression tests',
                    avr_compiler=capture([gcc, '--version']).splitlines()[0],
                    cores=cores,
                    libraries=json.loads(arduino('lib', 'list', '--format', 'json')),
                    sanitizer_probes='PASS: C++17, ASan and UBSan positive/negative runtime probes' if host_available else 'NOT RUN: Windows build-only backend')
    write_json(DEV / 'environment-manifest.json', manifest)
    # Used in a VS Code Remote WSL window or the native Windows build backend.
    write_json(ROOT / '.vscode/c_cpp_properties.json', {
        'version': 4, 'configurations': [{
            'name': 'B20Plus DEV', 'compilerPath': str(gcc),
            'compilerArgs': ['-mmcu=atmega2560'], 'intelliSenseMode': '${default}',
            'cppStandard': 'gnu++11', 'cStandard': 'gnu11',
            'defines': ['F_CPU=16000000L', 'ARDUINO=10607', 'ARDUINO_AVR_MEGA2560', 'ARDUINO_ARCH_AVR'],
            'includePath': [str(ROOT / 'ReBrewie'), str(core / 'cores/arduino'),
                            str(core / 'variants/mega'), str(core / 'libraries/SPI/src'),
                            str(DEV / 'arduino/user/libraries/OneWire'),
                            str(DEV / 'arduino/user/libraries/DallasTemperature')],
            'compileCommands': str(DEV / 'build/first/compile_commands.json')
        }]})
    print('PASS pinned Arduino environment and B20+' + (', C++17 and sanitizer runtimes' if host_available else ' (Windows build only)'), flush=True)
    return manifest


def sanitizer_probe():
    with tempfile.TemporaryDirectory() as tmp:
        src, exe = Path(tmp) / 'probe.cpp', Path(tmp) / ('probe.exe' if NATIVE else 'probe')
        src.write_text('#include <cstdlib>\nint main(int argc,char**){'
                       'if(argc==2){volatile int n=2147483647;return n+1;}'
                       'if(argc==3){int *p=new int[1];p[2]=argc;return p[2];}return 0;}\n')
        run([HOST_BIN / 'g++.exe' if NATIVE else 'g++', '-std=c++17', '-O0', '-fsanitize=address,undefined',
             '-fno-omit-frame-pointer', *([] if NATIVE else ['-no-pie']), src, '-o', exe])
        probe_env = dict(ENV, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1', UBSAN_OPTIONS='halt_on_error=1')
        subprocess.run([str(exe)], env=probe_env, check=True)
        for args, marker in ((['ubsan'], 'runtime error:'), (['asan', 'asan'], 'AddressSanitizer')):
            result = subprocess.run([str(exe), *args], env=probe_env, text=True, capture_output=True)
            if result.returncode == 0 or marker not in result.stderr:
                raise RuntimeError(f'Sanitizer negative probe failed: {marker}')


def regressions(simulation_only=False):
    verify()
    discovered = sorted((ROOT / 'tests').glob('*.py'))
    commands = [[sys.executable, str(p.relative_to(ROOT))] for p in discovered
                if p.name != 'full_brew_simulation.py']
    simulations = [[sys.executable, 'tests/full_brew_simulation.py', *flags, '--sanitize']
                   for flags in ([], ['--real-pump'], ['--real-valve'])]
    commands = simulations if simulation_only else commands + simulations
    results = []
    log_dir = DEV / 'test-results'
    log_dir.mkdir(parents=True, exist_ok=True)
    for index, command in enumerate(commands):
        print('RUN ' + ' '.join(command[1:]), flush=True)
        start = time.monotonic()
        log = log_dir / f'{index:02d}-{Path(command[1]).stem}.log'
        with log.open('w') as stream:
            result = subprocess.run(command, env=ENV, text=True, stdout=stream, stderr=subprocess.STDOUT)
        results.append(dict(command=command[1:], exit_code=result.returncode,
                            seconds=round(time.monotonic() - start, 2), log=str(log.relative_to(ROOT))))
        print(('PASS ' if result.returncode == 0 else 'FAIL ') + str(log.relative_to(ROOT)), flush=True)
        if result.returncode:
            print(log.read_text(), flush=True)
    write_json(log_dir / ('simulation-results.json' if simulation_only else 'results.json'), results)
    if any(r['exit_code'] for r in results):
        raise RuntimeError('Regression failure; inspect saved logs')
    if NATIVE and not HOST_BIN.is_dir():
        raise RuntimeError('Native attempts recorded; install a sanitizer-capable host compiler')


def validate_hex(path):
    lines = path.read_text().splitlines()
    if not lines or lines[-1] != ':00000001FF':
        raise RuntimeError('Missing Intel HEX EOF')
    for line in lines:
        if not line.startswith(':'):
            raise RuntimeError('Invalid Intel HEX record')
        raw = bytes.fromhex(line[1:])
        if len(raw) != raw[0] + 5 or sum(raw) % 256:
            raise RuntimeError('Invalid Intel HEX length/checksum')
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build():
    environment = verify()
    revision = capture(['git', 'rev-parse', 'HEAD'])
    flags = f'compiler.cpp.extra_flags=-DRB_BUILD_ID=0x{revision[:8]}UL'
    outputs = []
    sizes = []
    for name in ('first', 'repeat'):
        build_dir = DEV / 'build' / name
        output = DEV / 'artifacts' / name
        output.mkdir(parents=True, exist_ok=True)
        (output / 'README-DEV.txt').write_text(
            'DEV ONLY - unqualified for physical installation.\n'
            'Every binary in this directory is for offline development and analysis.\n')
        args = [CLI, 'compile', '--clean', '--fqbn', LOCK['fqbn'], '--build-property', flags,
                '--build-path', build_dir, '--output-dir', output, ROOT / 'ReBrewie']
        result = subprocess.run([str(x) for x in args], env=ENV, text=True, encoding='utf-8', errors='replace',
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / 'compile.log').write_text(result.stdout)
        print(result.stdout, flush=True)
        result.check_returncode()
        # A compilation database supports navigation in Remote WSL.
        if name == 'first':
            run([CLI, 'compile', '--fqbn', LOCK['fqbn'], '--build-property', flags,
                 '--build-path', build_dir, '--only-compilation-database', ROOT / 'ReBrewie'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            database = json.loads((build_dir / 'compile_commands.json').read_text())
            sketch_args = next(entry['arguments'] for entry in database
                               if entry['file'].endswith('ReBrewie.ino.cpp'))
            required = {'-mmcu=atmega2560', '-DARDUINO_AVR_MEGA2560',
                        f'-DRB_BUILD_ID=0x{revision[:8]}UL'}
            if not required.issubset(sketch_args) or LOCK['avr_gcc'] not in sketch_args[0]:
                raise RuntimeError('Compilation database target/compiler/build ID mismatch')
        firmware = output / 'ReBrewie.ino.hex'
        digest = validate_hex(firmware)
        labeled = output / 'Rabalder-B20Plus-DEV-unvalidated.hex'
        shutil.copyfile(firmware, labeled)
        outputs.append(dict(path=str(labeled.relative_to(ROOT)), sha256=digest))
        elf = output / 'ReBrewie.ino.elf'
        size_tool = DEV / 'arduino/data/packages/arduino/tools/avr-gcc' / LOCK['avr_gcc'] / ('bin/avr-size.exe' if NATIVE else 'bin/avr-size')
        section_output = capture([size_tool, '-A', elf])
        sections = {m[0]: int(m[1]) for m in re.findall(r'^(\.\S+)\s+(\d+)\s+\d+', section_output, re.M)}
        sizes.append(dict(flash_bytes=sections.get('.text', 0) + sections.get('.data', 0),
                          sram_bytes=sections.get('.data', 0) + sections.get('.bss', 0) + sections.get('.noinit', 0)))
    manifest = dict(status='DEV - unqualified for physical installation', source_commit=revision,
                    firmware_dirty=bool(capture(['git', 'status', '--porcelain', '--', 'ReBrewie'])),
                    build_property=flags, environment=environment, artifacts=outputs, sizes=sizes,
                    reproducible=outputs[0]['sha256'] == outputs[1]['sha256'],
                    flash_limit=253952, sram_limit=8192)
    write_json(DEV / 'artifacts/build-manifest.json', manifest)
    if not manifest['reproducible'] or sizes[0] != sizes[1]:
        raise RuntimeError('Independent clean builds differ; inspect manifest')
    print('PASS two clean DEV builds: Intel HEX checksums, SHA-256 and reproducibility', flush=True)
    print(json.dumps(dict(sha256=outputs[0]['sha256'], **sizes[0]), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['setup', 'setup-host', 'verify', 'verify-host', 'test', 'simulate', 'build'])
    args = parser.parse_args()
    {'setup': setup, 'setup-host': setup_host, 'verify': verify,
     'verify-host': lambda: verify(require_host=True), 'test': regressions,
     'simulate': lambda: regressions(True), 'build': build}[args.action]()


if __name__ == '__main__':
    main()
