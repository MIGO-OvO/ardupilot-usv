"""AP_FLAKE8_CLEAN: build a disposable Linux SITL with test-only source inserts."""
import argparse
import pathlib
import shutil
import subprocess

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def git(repo, *args):
    return subprocess.check_output(['git', '-C', str(repo), *args], text=True).strip()


BASE = git(ROOT, 'rev-parse', 'HEAD')


def export(repo, sha, path):
    path.mkdir(parents=True, exist_ok=True)
    with subprocess.Popen(['git', '-C', str(repo), 'archive', sha], stdout=subprocess.PIPE) as source:
        subprocess.run(['tar', '-xf', '-', '-C', str(path)], stdin=source.stdout, check=True)
        if source.wait() != 0:
            raise RuntimeError('source export failed')


def stage(work, field=False):
    # Only inject disturbances and record the real AUTO controller in the disposable copy.
    if work == ROOT or git(work, 'rev-parse', 'HEAD') != BASE or not (work / '.usv-lab-copy').is_file():
        raise ValueError('not the disposable lab tree')
    hooks = [('libraries/SITL/SIM_Sailboat.cpp', '    // update wind\n', 'plant.inc'),
             ('libraries/SITL/SIM_GPS.cpp', '    // Applying GPS glitch\n', 'gps.inc'),
             ('libraries/AP_NavEKF3/AP_NavEKF3_MagFusion.cpp',
              '    // Vehicles that can use a zero sideslip assumption (Planes) are a special case\n', 'yaw_injection.inc'),
             ('Rover/usv_navigation.cpp', '    const bool trigger_off = enabled && !check_trigger();\n', 'trace.inc')]
    if field:
        hooks[-1] = ('Rover/mode.cpp', '    // pass desired speed to throttle controller\n', 'stock.inc')
    for name, anchor, code in hooks:
        src = git(ROOT, 'show', BASE + ':' + name) + '\n'
        if src.count(anchor) != 1:
            raise ValueError(name)
        insert = (HERE / code).read_text()
        if code == 'trace.inc' and BASE.startswith('933413f268'):
            insert = git(ROOT, 'show', BASE + ':tests/usv_navigation/trace.inc') + '\n'
        src = src.replace(anchor, insert + '\n' + anchor)
        if code == 'trace.inc':
            record = '    if (reason != USVStop::None) {\n'
            if src.count(record) != 1:
                raise ValueError(record)
            src = src.replace(record, '    record_nav(speed, turn_rate, reason);\n' + record)
        (work / name).write_text(src)


def build(work, jobs, field=False):
    work.mkdir(parents=True, exist_ok=False)
    export(ROOT, BASE, work)
    modules = ('waf', 'mavlink', 'mavlink/pymavlink', 'DroneCAN/DSDL', 'DroneCAN/dronecan_dsdlc',
               'DroneCAN/libcanard', 'DroneCAN/pydronecan', 'gtest', 'littlefs', 'lwip', 'gbenchmark',
               'Micro-CDR', 'Micro-XRCE-DDS-Client')
    for name in modules:
        rel = 'modules/' + name
        if name == 'mavlink/pymavlink':
            mavlink = git(ROOT, 'rev-parse', BASE + ':modules/mavlink')
            sha = git(ROOT / 'modules/mavlink', 'rev-parse', mavlink + ':pymavlink')
        else:
            sha = git(ROOT, 'rev-parse', BASE + ':' + rel)
        export(ROOT / rel, sha, work / rel)
    git(work, 'init', '-q')
    objects = git(ROOT, 'rev-parse', '--path-format=absolute', '--git-path', 'objects')
    (work / '.git/objects/info/alternates').write_text(objects + '\n')
    git(work, 'update-ref', 'HEAD', BASE)
    (work / '.usv-lab-copy').touch()
    stage(work, field)
    subprocess.run(['./waf', 'configure', '--board', 'sitl', '--no-submodule-update'], cwd=work, check=True)
    subprocess.run(['./waf', 'rover', '-j', str(jobs)], cwd=work, check=True)
    shutil.copy2(work / 'build/sitl/bin/ardurover', work / 'ardurover-lab')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('new_directory', type=pathlib.Path)
    parser.add_argument('-j', type=int, default=8)
    versions = parser.add_mutually_exclusive_group()
    versions.add_argument('--field', action='store_true', help='build recorded revision with the same plant')
    versions.add_argument('--previous', action='store_true', help='build the preceding 933413f268 release')
    args = parser.parse_args()
    if args.field:
        BASE = git(ROOT, 'rev-parse', '0b33a7fa31')
    if args.previous:
        BASE = git(ROOT, 'rev-parse', '933413f268')
    build(args.new_directory.resolve(), args.j, args.field)
