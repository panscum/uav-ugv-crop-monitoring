#!/usr/bin/env python3
"""
send_map.py - copy a map package to the UGV's Orange Pi over Wi-Fi.

    python3 send_map.py ~/recordings/<run>/map_package --to orangepi@192.168.4.1

It checks the package against its MANIFEST.sha256, copies it to the UGV as
<dest>/<name>.partial, then renames it to <dest>/<name> and creates a READY file
inside it. The UGV (ugv_navigation/scripts/map_receiver.py) only ever reads folders
with READY in them, so it never sees a half-copied map.

Uses scp/ssh, so set up a key once to avoid password prompts in the field:
    ssh-keygen -t ed25519          (on the XU4, press Enter at every question)
    ssh-copy-id orangepi@<ugv-ip>
"""

import argparse
import hashlib
import os
import shlex
import subprocess
import sys
import time


def verify_manifest(pkg):
    """Return a list of problems (empty = package is complete and unchanged)."""
    man = os.path.join(pkg, "MANIFEST.sha256")
    if not os.path.exists(man):
        return ["MANIFEST.sha256 missing"]
    problems = []
    with open(man) as f:
        for line in f:
            if not line.strip():
                continue
            digest, name = line.split(None, 1)
            path = os.path.join(pkg, name.strip())
            if not os.path.exists(path):
                problems.append("%s missing" % name.strip())
                continue
            h = hashlib.sha256()
            with open(path, "rb") as g:
                for chunk in iter(lambda: g.read(1 << 16), b""):
                    h.update(chunk)
            if h.hexdigest() != digest:
                problems.append("%s does not match its checksum" % name.strip())
    return problems


def run(cmd, dry):
    print("  $ " + " ".join(shlex.quote(c) for c in cmd))
    if dry:
        return 0
    return subprocess.run(cmd).returncode


def main():
    p = argparse.ArgumentParser(description="Send a map package to the UGV")
    p.add_argument("package", help="map package folder (from build_map.py)")
    p.add_argument("--to", required=True, help="user@host of the UGV computer")
    p.add_argument("--dest", default="maps/incoming", help="folder on the UGV, relative to its home")
    p.add_argument("--name", default=None, help="package name on the UGV (default field_map_<time>)")
    p.add_argument("--retries", type=int, default=3)
    p.add_argument("--dry-run", action="store_true", help="print the commands only")
    args = p.parse_args()

    pkg = os.path.expanduser(args.package).rstrip("/")
    problems = verify_manifest(pkg)
    if problems:
        sys.exit("Not sending, the package is incomplete: " + "; ".join(problems))
    name = args.name or "field_map_" + time.strftime("%Y%m%d_%H%M%S")
    dest = args.dest.rstrip("/")
    opts = ["-o", "ConnectTimeout=5", "-o", "BatchMode=yes"]
    partial, final = "%s/%s.partial" % (dest, name), "%s/%s" % (dest, name)
    remote = ("mkdir -p {d} && rm -rf {p} {f}".format(d=shlex.quote(dest), p=shlex.quote(partial),
                                                       f=shlex.quote(final)))
    finish = ("mv {p} {f} && touch {f}/READY".format(p=shlex.quote(partial), f=shlex.quote(final)))
    for attempt in range(1, args.retries + 1):
        print("Sending %s to %s:%s (attempt %d)" % (pkg, args.to, final, attempt))
        if (run(["ssh"] + opts + [args.to, remote], args.dry_run) == 0 and
                run(["scp"] + opts + ["-r", "-q", pkg, "%s:%s" % (args.to, partial)], args.dry_run) == 0 and
                run(["ssh"] + opts + [args.to, finish], args.dry_run) == 0):
            print("Map delivered: %s:%s" % (args.to, final))
            return
        time.sleep(2)
    sys.exit("Could not deliver the map. Check Wi-Fi, the UGV's address, and that `ssh %s` works "
             "without a password (see the top of this file)." % args.to)


if __name__ == "__main__":
    main()
