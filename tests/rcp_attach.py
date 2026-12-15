#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
"""End-to-end test of ot-aic8800-rcp, offline and on Linux.

Builds ot-aic8800-rcp, OpenThread's simulation ot-cli-ftd and posix ot-cli (from the OpenThread source
the RCP build fetched) and tests/fake_radio.c. Starts a simulated leader (node 1), the fake radio (node 2)
and posix ot-cli on spinel+hdlc+forkpty://ot-aic8800-rcp?forkpty-arg=<fake radio socket>, then checks that
our node attaches as a child, becomes a router, and pings the leader both ways. Each program's
output is kept in <build dir>/run/<program>.log.

Usage (inside `nix develop`): python3 tests/rcp_attach.py <build dir>
"""
import os
import re
import subprocess
import sys
import threading
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Failure(Exception):
    pass


class Program:
    """A CLI program whose output is collected by a thread."""

    def __init__(self, name, argv, cwd):
        self.name = name
        self.argv = argv
        self.out = ""
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(argv, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, errors="replace", bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            with self.lock:
                self.out += line

    def wait_for(self, pattern, start, timeout):
        """Returns the regex match in the output after offset start, or raises Failure."""
        deadline = time.monotonic() + timeout
        while True:
            with self.lock:
                m = re.compile(pattern, re.M).search(self.out, start)
            if m:
                return m
            if self.proc.poll() is not None:
                raise Failure(f"{self.name} exited with status {self.proc.returncode}")
            if time.monotonic() > deadline:
                raise Failure(f"{self.name}: no /{pattern}/ within {timeout} s")
            time.sleep(0.05)

    def cmd(self, line, timeout=10):
        """Runs a CLI command; returns its output, or raises Failure on Error or timeout."""
        with self.lock:
            start = len(self.out)
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        m = self.wait_for(r"^(?:> )?(Done|Error.*)$", start, timeout)
        # Output after a prompt starts on the prompt's line.
        reply = re.sub(r"^> ?", "", self.out[start:m.start()], flags=re.M)
        if m.group(1) != "Done":
            raise Failure(f"{self.name}: '{line}' failed: {m.group(1)}\n{reply}")
        return reply

    def poll_state(self, states, timeout):
        """Polls `state` until it is one of states; returns it."""
        deadline = time.monotonic() + timeout
        while True:
            state = self.cmd("state").strip().splitlines()[-1].strip()
            if state in states:
                return state
            if time.monotonic() > deadline:
                raise Failure(f"{self.name}: state is {state}, not {'/'.join(states)} after {timeout} s")
            time.sleep(1)

    def stop(self, log):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        with open(log, "w") as f:
            f.write(self.out)


def run(argv, log):
    print("+ " + " ".join(argv), flush=True)
    with open(log, "w") as f:
        if subprocess.run(argv, stdout=f, stderr=subprocess.STDOUT).returncode != 0:
            with open(log) as f:
                raise Failure(f"{' '.join(argv)} failed:\n{f.read()[-4000:]}")


def build(b):
    ot = os.path.join(b, "rcp", "_deps", "openthread-src")
    common = ["-G", "Ninja", "-DOT_COMPILE_WARNING_AS_ERROR=OFF", "-DOT_APP_NCP=OFF", "-DOT_APP_RCP=OFF",
              "-DOT_RCP=OFF", "-DOT_MTD=OFF", "-DOT_POSIX_SETTINGS_PATH=\"tmp\""]
    run(["cmake", "-S", os.path.join(REPO, "rcp"), "-B", os.path.join(b, "rcp"), "-G", "Ninja"], f"{b}/rcp-cmake.log")
    run(["ninja", "-C", os.path.join(b, "rcp"), "ot-rcp"], f"{b}/rcp-ninja.log")
    run(["cmake", "-S", ot, "-B", os.path.join(b, "sim"), "-DOT_PLATFORM=simulation"] + common, f"{b}/sim-cmake.log")
    run(["ninja", "-C", os.path.join(b, "sim"), "ot-cli-ftd"], f"{b}/sim-ninja.log")
    run(["cmake", "-S", ot, "-B", os.path.join(b, "posix"), "-DOT_PLATFORM=posix", "-DOT_PLATFORM_NETIF=OFF",
         "-DOT_PLATFORM_UDP=OFF"] + common, f"{b}/posix-cmake.log")
    run(["ninja", "-C", os.path.join(b, "posix"), "ot-cli"], f"{b}/posix-ninja.log")
    run(["cc", "-std=c11", "-D_DEFAULT_SOURCE", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(REPO, "include"),
         "-o", os.path.join(b, "fake_radio"), os.path.join(REPO, "tests", "fake_radio.c")], f"{b}/fake-cc.log")


def ping(src, dst_addr):
    reply = src.cmd(f"ping {dst_addr} 32 3 1", timeout=15)
    m = re.search(r"(\d+) packets transmitted, (\d+) packets received", reply)
    if not m or m.group(2) == "0":
        raise Failure(f"{src.name}: ping {dst_addr}:\n{reply}")
    print(f"  {src.name} -> {dst_addr}: {m.group(0)}", flush=True)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    b = os.path.abspath(sys.argv[1])
    run_dir = os.path.join(b, "run")
    os.makedirs(os.path.join(run_dir, "tmp"), exist_ok=True)
    sock = os.path.join(run_dir, "radio.sock")
    if os.path.exists(sock):
        os.unlink(sock)

    programs = []
    step = "build"
    try:
        build(b)

        step = "start the simulated leader"
        leader = Program("leader", [os.path.join(b, "sim", "examples", "apps", "cli", "ot-cli-ftd"), "1"], run_dir)
        programs.append(leader)
        leader.cmd("dataset init new")
        leader.cmd("dataset commit active")
        leader.cmd("ifconfig up")
        leader.cmd("thread start")
        leader.poll_state(["leader"], 30)
        dataset = leader.cmd("dataset active -x").strip().splitlines()[-1].strip()
        leader_mleid = leader.cmd("ipaddr mleid").strip().splitlines()[-1].strip()
        print(f"  leader up, ML-EID {leader_mleid}", flush=True)

        step = "start the fake radio"
        fake = Program("fake_radio", [os.path.join(b, "fake_radio"), sock, "2"], run_dir)
        programs.append(fake)
        fake.wait_for(r"^listening on", 0, 10)

        step = "start posix ot-cli on ot-aic8800-rcp"
        url = f"spinel+hdlc+forkpty://{os.path.join(b, 'rcp', 'ot-aic8800-rcp')}?forkpty-arg={sock}"
        node = Program("ot-cli", [os.path.join(b, "posix", "src", "posix", "ot-cli"), "-v", url], run_dir)
        programs.append(node)
        version = node.cmd("rcp version", timeout=20).strip().splitlines()[-1]
        print(f"  RCP: {version}", flush=True)

        step = "attach as a child"
        node.cmd(f"dataset set active {dataset}")
        node.cmd("routerselectionjitter 5")
        node.cmd("ifconfig up")
        node.cmd("thread start")
        node.poll_state(["child"], 60)
        print("  child", flush=True)

        step = "become a router"
        node.poll_state(["router"], 60)
        print("  router", flush=True)

        step = "ping"
        node_mleid = node.cmd("ipaddr mleid").strip().splitlines()[-1].strip()
        ping(node, leader_mleid)
        ping(leader, node_mleid)
        print("PASS", flush=True)
    except Failure as e:
        print(f"FAIL at step '{step}': {e}", flush=True)
        for p in programs:
            print(f"\n----- {p.name} ({' '.join(p.argv)}) -----\n{p.out[-6000:]}", flush=True)
        sys.exit(1)
    finally:
        for p in reversed(programs):
            p.stop(os.path.join(run_dir, p.name + ".log"))


if __name__ == "__main__":
    main()
