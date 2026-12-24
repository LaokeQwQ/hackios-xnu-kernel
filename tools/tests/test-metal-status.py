#!/usr/bin/env python3
"""Exercise the command buffer's C atomics without pretending to run a GPU.

The Objective-C/Metal handler and shared event tests still require macOS.
Here we compile the exact queue enum, initial store, status accessor, enqueue
body and committed store, then race enqueue with publication in both orders.
"""
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / "tools/userland-driver"


def only(text, pattern):
    matches = re.findall(pattern, text, re.M | re.S)
    if len(matches) != 1:
        raise ValueError(f"expected one match, got {len(matches)}: {pattern}")
    return matches[0]


def render():
    queue = (ROOT / "annibalemetal_queue.inc").read_text(encoding="utf-8")
    source = (ROOT / "annibalemetal_commandbuffer.inc").read_text(encoding="utf-8")
    submit = (ROOT / "annibalemetal_commandbuffer_submit.inc").read_text(encoding="utf-8")
    status = only(queue, r"^enum \{\s*RW_CB_NOT_ENQUEUED[^}]*\};")
    initial = only(source, r"^- \(instancetype\)initWithAnnibaleQueue:.*?^\}")
    initial = only(initial, r"__atomic_store_n\(&_status,[^;]+;")
    getter = only(source, r"^- \(NSUInteger\)status (\{[^}]+\})")
    enqueue = only(source, r"^- \(void\)enqueue\s+(\{[^}]+\})")
    publications = re.findall(r"__atomic_store_n\(&_status,\s*RW_CB_COMMITTED,[^;]+;", submit)
    if not publications or len(set(publications)) != 1:
        raise ValueError("review changes in command-buffer commit publication")
    failure = only(source, r"^- \(void\)failWith:.*?^\}")
    if only(failure, r'errorWithDomain:@"AnnibaleMetal"\s+code:(\d+)') != "1":
        raise ValueError("internal error must not report revoked access")
    return (HARNESS.replace("@ENUM@", status).replace("@INITIAL@", initial)
            .replace("@GET@", getter).replace("@ENQUEUE@", enqueue)
            .replace("@PUBLISH@", publications[0]))


HARNESS = r"""
#include <atomic>
#include <cassert>
#include <cstddef>
#include <thread>

using NSUInteger = std::size_t;
@ENUM@
static_assert(RW_CB_NOT_ENQUEUED == 0 && RW_CB_ENQUEUED == 1 && RW_CB_COMMITTED == 2 &&
              RW_CB_SCHEDULED == 3 && RW_CB_COMPLETED == 4 && RW_CB_ERROR == 5, "status ABI");
struct Command {
    NSUInteger _status = 0xf;
    Command() { @INITIAL@ }
    NSUInteger status() @GET@
    void enqueue() @ENQUEUE@
    void publish() { @PUBLISH@ }
};

int main() {
    Command fresh;
    assert(fresh.status() == 0);
    fresh.enqueue();
    assert(fresh.status() == 1);
    fresh.enqueue();
    assert(fresh.status() == 1);
    for (unsigned status = RW_CB_COMMITTED; status <= RW_CB_ERROR; ++status) {
        __atomic_store_n(&fresh._status, status, __ATOMIC_RELEASE);
        fresh.enqueue();
        assert(fresh.status() == status);
    }

    constexpr size_t count = 8192;
    Command *entries = new Command[count];
    std::atomic<bool> go{false};
    std::thread producer([&]() {
        while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
        for (size_t i = 0; i < count; ++i) entries[i].publish();
    });
    go.store(true, std::memory_order_release);
    for (size_t i = count; i > 0; --i) entries[i-1].enqueue();
    producer.join();
    for (size_t i = 0; i < count; ++i) {
        assert(entries[i].status() == RW_CB_COMMITTED);
        entries[i].enqueue();
        assert(entries[i].status() == RW_CB_COMMITTED);
    }
    delete[] entries;
}
"""


def main():
    cxx = shlex.split(os.environ.get("CXX", "g++" if os.name == "nt" else "c++"))
    san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="metal-status-") as d:
        src = Path(d) / "status.cpp"
        exe = src.with_suffix(".exe" if os.name == "nt" else "")
        src.write_text(render(), encoding="utf-8")
        subprocess.run([*cxx, "-std=c++17", "-pthread", "-O2", "-Wall", "-Wextra", "-Werror",
                        *san, str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=20)
    print("PASS: Metal queue status, enqueue/commit publication, terminal states and error mapping")


if __name__ == "__main__":
    main()
