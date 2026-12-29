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


def stage(work):
    # Only inject disturbances and record the real AUTO controller in the disposable copy.
    if work == ROOT or git(work, 'rev-parse', 'HEAD') != BASE or not (work / '.usv-lab-copy').is_file():
        raise ValueError('not the disposable lab tree')
    hooks = [('libraries/SITL/SIM_Sailboat.cpp', '    // update wind\n', 'plant.inc'),
             ('libraries/AP_NavEKF3/AP_NavEKF3_MagFusion.cpp',
              '    // Vehicles that can use a zero sideslip assumption (Planes) are a special case\n', 'yaw_injection.inc'),
             ('Rover/usv_navigation.cpp', '    const bool trigger_off = enabled && !check_trigger();\n', 'trace.inc')]
    for name, anchor, code in hooks:
        src = git(ROOT, 'show', BASE + ':' + name) + '\n'
        if src.count(anchor) != 1:
            raise ValueError(name)
        src = src.replace(anchor, (HERE / code).read_text() + '\n' + anchor)
        if code == 'trace.inc':
            record = '    if (reason != USVStop::None) {\n'
            if src.count(record) != 1:
                raise ValueError(record)
            src = src.replace(record, '    record_nav(speed, turn_rate, reason);\n' + record)
        (work / name).write_text(src)


def build(work, jobs):
    work.mkdir(parents=True, exist_ok=False)
    export(ROOT, BASE, work)
    modules = ('waf', 'mavlink', 'mavlink/pymavlink', 'DroneCAN/DSDL', 'DroneCAN/dronecan_dsdlc',
               'DroneCAN/libcanard', 'DroneCAN/pydronecan', 'gtest', 'littlefs', 'lwip', 'gbenchmark',
               'Micro-CDR', 'Micro-XRCE-DDS-Client')
    for name in modules:
        rel = 'modules/' + name
        if name == 'mavlink/pymavlink':
            sha = git(ROOT / 'modules/mavlink', 'rev-parse', git(ROOT, 'rev-parse', BASE + ':modules/mavlink') + ':pymavlink')
        else:
            sha = git(ROOT, 'rev-parse', BASE + ':' + rel)
        export(ROOT / rel, sha, work / rel)
    git(work, 'init', '-q')
    objects = git(ROOT, 'rev-parse', '--path-format=absolute', '--git-path', 'objects')
    (work / '.git/objects/info/alternates').write_text(objects + '\n')
    git(work, 'update-ref', 'HEAD', BASE)
    (work / '.usv-lab-copy').touch()
    stage(work)
    subprocess.run(['./waf', 'configure', '--board', 'sitl', '--no-submodule-update'], cwd=work, check=True)
    subprocess.run(['./waf', 'rover', '-j', str(jobs)], cwd=work, check=True)
    shutil.copy2(work / 'build/sitl/bin/ardurover', work / 'ardurover-lab')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('new_directory', type=pathlib.Path)
    parser.add_argument('-j', type=int, default=8)
    args = parser.parse_args()
    build(args.new_directory.resolve(), args.j)
