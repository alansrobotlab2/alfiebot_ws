"""Bound this machine's NVMe lost-interrupt stalls to a few tens of ms, without root.

On the Orin (L4T R39, kernel 6.8.12-tegra) an NVMe completion interrupt is sometimes lost; the
reader then sleeps until the 30 s NVMe timeout ("nvme0: I/O tag ... timeout, completion polled").
The completion itself is sitting in the queue: the next interrupt on the same queue delivers it.
NVMe queues are one per CPU, and a read on another queue does not help, so this keeps one thread
pinned to each CPU and has each do one 4 KiB O_DIRECT read every --interval-ms. A lost interrupt
then costs at most about one interval instead of 30 s.

  python3 nvme_irq_heartbeat.py /boot/Image   # any file >= 8 KiB on the drive

Cost at the default 50 ms on 12 CPUs: 240 reads/s of 4 KiB. Standard library only, so it runs
under the system python. Installed on the Orin as a systemd user service by install.sh in this
directory. This is a workaround (NVIDIA forum thread 380388, "Nvme timeout, completion polled");
the fix belongs in the kernel's PCIe MSI path. The stall probe and the 2026-12-04 investigation
notes are in ~/mlc-llm (scripts/nvme_lost_irq_probe.py, worklog.md).
"""
import argparse, mmap, os, random, signal, sys, threading, time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("path", help="a file on the NVMe drive, opened read-only")
ap.add_argument("--interval-ms", type=float, default=50)
a = ap.parse_args()

size = os.stat(a.path).st_size
if size < 8192:
    raise SystemExit(f"{a.path} is smaller than 8 KiB")
pages = size // 4096
stop = threading.Event()
dead = []  # a CPU without its thread is a CPU without protection: exit and let the supervisor restart
cpus = sorted(os.sched_getaffinity(0))


def beat(cpu, phase):
    try:
        os.sched_setaffinity(0, {cpu})  # pid 0 = this thread
        buf = mmap.mmap(-1, 4096)  # page-aligned, as O_DIRECT needs
        fd = os.open(a.path, os.O_RDONLY | os.O_DIRECT)
        stop.wait(phase)
        errors = 0
        while not stop.is_set():
            try:
                os.preadv(fd, [buf], random.randrange(pages) * 4096)
                errors = 0
            except OSError as e:  # e.g. the file was replaced under us: reopen, give up after 10 in a row
                errors += 1
                print(f"cpu {cpu}: {e}", file=sys.stderr, flush=True)
                if errors >= 10:
                    raise
                stop.wait(1)
                os.close(fd)
                fd = os.open(a.path, os.O_RDONLY | os.O_DIRECT)
            stop.wait(a.interval_ms / 1e3)
        os.close(fd)
    except BaseException as e:  # pylint: disable=broad-except
        print(f"cpu {cpu}: heartbeat thread died: {e!r}", file=sys.stderr, flush=True)
        dead.append(cpu)
        stop.set()


threads = [
    threading.Thread(target=beat, args=(c, i * a.interval_ms / 1e3 / len(cpus)), daemon=True)
    for i, c in enumerate(cpus)
]
for t in threads:
    t.start()
signal.signal(signal.SIGTERM, lambda *_: stop.set())
print(f"heartbeat on {len(cpus)} CPUs every {a.interval_ms:g} ms, pid {os.getpid()}", flush=True)
try:
    while not stop.is_set():
        stop.wait(3600)
except KeyboardInterrupt:
    stop.set()
sys.exit(1 if dead else 0)
