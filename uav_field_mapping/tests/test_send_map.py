#!/usr/bin/env python3
"""
Tests send_map.py's delivery steps without a network: stand-in `ssh` and `scp`
commands act on a local folder that plays the UGV's home directory. Checks that a
good package arrives with READY, and that a damaged package is refused.

    python3 tests/test_send_map.py
"""
import os
import shutil
import stat
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, HERE)
import sim_field as S              # noqa: E402

results = []


def check(name, cond, detail=""):
    print("%-40s %s  %s" % (name, "PASS" if cond else "FAIL", detail))
    results.append(cond)


tmp = tempfile.mkdtemp(prefix="sendmap_")
try:
    ugv_home = os.path.join(tmp, "ugv_home")
    os.makedirs(ugv_home)
    fake = os.path.join(tmp, "bin")
    os.makedirs(fake)
    with open(os.path.join(fake, "ssh"), "w") as f:      # ssh [opts] host CMD -> run CMD in ugv_home
        f.write('#!/bin/sh\nfor last; do :; done\ncd "%s" && sh -c "$last"\n' % ugv_home)
    with open(os.path.join(fake, "scp"), "w") as f:      # scp [opts] -r -q SRC host:DEST
        f.write('#!/bin/sh\nfor a; do prev2=$prev; prev=$a; done\n'
                'dest=${prev#*:}\ncp -r "$prev2" "%s/$dest"\n' % ugv_home)
    for n in ("ssh", "scp"):
        os.chmod(os.path.join(fake, n), stat.S_IRWXU)
    env = dict(os.environ, PATH=fake + os.pathsep + os.environ["PATH"])

    run = os.path.join(tmp, "run")
    poses = S.survey_poses()[:120]
    S.write_recording(run, poses, S.Renderer(S.make_texture()))
    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "build_map.py"), run, "--quiet"],
                       capture_output=True, text=True)
    check("package built", r.returncode == 0, r.stderr.strip()[-150:])
    pkg = os.path.join(run, "map_package")

    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "send_map.py"), pkg, "--to", "orangepi@ugv",
                        "--name", "field_map_test"], capture_output=True, text=True, env=env)
    final = os.path.join(ugv_home, "maps", "incoming", "field_map_test")
    check("delivered", r.returncode == 0 and os.path.isdir(final), r.stdout.strip().split("\n")[-1])
    check("READY written last, no .partial left", os.path.exists(os.path.join(final, "READY")) and
          not os.path.exists(final + ".partial"))
    check("same files as sent", sorted(os.listdir(final)) == sorted(os.listdir(pkg) + ["READY"]))

    with open(os.path.join(pkg, "map.json"), "a") as f:
        f.write(" ")
    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "send_map.py"), pkg, "--to", "orangepi@ugv",
                        "--name", "broken"], capture_output=True, text=True, env=env)
    check("damaged package refused", r.returncode != 0 and
          not os.path.exists(os.path.join(ugv_home, "maps", "incoming", "broken")), r.stderr.strip()[-70:])
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print("ALL PASSED" if all(results) else "SOME FAILED")
sys.exit(0 if all(results) else 1)
