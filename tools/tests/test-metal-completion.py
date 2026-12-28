#!/usr/bin/env python3
"""在 macOS 上提取实际驱动与 AIR 函数，检查提交、完成和资源持有顺序。"""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root', type=Path, default=ROOT)
parser.add_argument('--air-source', type=Path,
                    default=ROOT.parent / 'hackios-xnu-userland/tools/mesa/air')
parser.add_argument('--work-dir', type=Path)
args = parser.parse_args()
SOURCE = args.source_root.resolve() / 'tools/userland-driver'
AIR = args.air_source.resolve()
temporary = tempfile.TemporaryDirectory(prefix='metal-completion-') if args.work_dir is None else None
OUT = Path(temporary.name) if temporary is not None else args.work_dir.resolve()
if temporary is None:
    OUT.mkdir(parents=True, exist_ok=False)
EXTRACTS = []


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()


def extract(path, marker):
    source = path.read_text()
    begin = source.index(marker)
    opening = source.index('{', begin)
    depth = 0
    tokens = re.finditer(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|//[^\n]*|/\*.*?\*/|[{}]', source[opening:], re.S)
    for token in tokens:
        if token.group() == '{':
            depth += 1
        elif token.group() == '}':
            depth -= 1
            if depth == 0:
                text = source[begin:opening + token.end()]
                EXTRACTS.append({'source': str(path), 'line': source[:begin].count('\n') + 1,
                                 'marker': marker, 'sha256': digest(text)})
                return text
    raise RuntimeError(marker)


def prepare(folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name in ['prefix.h', 'main.inc']:
        shutil.copyfile(HERE / ('metal-completion-' + name), folder / ('fixture-' + name))
    air = (AIR / 'air_metal.c').read_text()
    lock_begin = air.index('static pthread_mutex_t rwa_lock')
    lock_end = air.index('\n\n', air.index('#define RWA_LOCKED'))
    locks = air[lock_begin:lock_end]
    timeout = re.search(r'#define RWA_FENCE_TIMEOUT_NS[^\n]+', air).group()
    EXTRACTS.append({'source': str(AIR / 'air_metal.c'), 'line': air[:lock_begin].count('\n') + 1,
                     'marker': 'RWA lock and timeout', 'sha256': digest(locks + '\n' + timeout)})
    fence = (AIR / 'air_metal_fence.inc').read_text()
    EXTRACTS.append({'source': str(AIR / 'air_metal_fence.inc'), 'line': 1,
                     'marker': 'entire fence implementation', 'sha256': digest(fence)})
    blocks = [locks, timeout,
              extract(AIR / 'air_metal_bind.inc', 'static int\nfinish_or_say_why'),
              extract(AIR / 'air_metal_bind.inc', 'int\nrwa_flush('),
              extract(AIR / 'air_metal_reflect_vertex.inc', 'int\nrwa_finish('), fence]
    (folder / 'air-extracts.inc').write_text('\n\n'.join(blocks) + '\n')
    rotation = extract(SOURCE / 'annibalemetal_blit.inc',
                       'if (work->copyKind == RW_COPY_ROTATION_LOAD || work->copyKind == RW_COPY_ROTATION_STORE)')
    (folder / 'rotation-extract.inc').write_text(rotation + '\n')
    blocks = [extract(SOURCE / 'annibalemetal_texture.inc', '- (instancetype)initWithAnnibaleDevice:'),
              extract(SOURCE / 'annibalemetal_texture.inc', '- (void)dealloc')]
    (folder / 'texture-extracts.inc').write_text('\n\n'.join(blocks) + '\n')
    work = (SOURCE / 'annibalemetal_work.inc').read_text()
    work = work[:work.index('@end') + len('@end')]
    (folder / 'work-extract.inc').write_text(work + '\n')
    EXTRACTS.append({'source': str(SOURCE / 'annibalemetal_work.inc'), 'line': 1,
                     'marker': 'work ownership implementation', 'sha256': digest(work)})
    queue = (SOURCE / 'annibalemetal_queue.inc').read_text()
    at = queue.index('RW_CB_NOT_ENQUEUED')
    enum = queue[queue.rfind('enum {', 0, at):queue.index('};', at) + 2]
    blocks = ['#include "fixture-prefix.h"', enum,
              extract(SOURCE / 'annibalemetal_commandbuffer.inc', '@implementation AnnibaleMetalCommandBuffer')]
    for marker in ['- (instancetype)initWithAnnibaleQueue:', '- (void)annibaleReturnSlot', '- (void)dealloc',
                   '- (void)recordWork:', '- (void)enqueue', '- (void)failWith:', '- (NSUInteger)status',
                   '- (NSError *)error', '- (id)device']:
        blocks.append(extract(SOURCE / 'annibalemetal_commandbuffer.inc', marker))
    blocks.append('''
- (unsigned)fixturePhase { return __atomic_load_n(&_phase, __ATOMIC_ACQUIRE); }
- (BOOL)runDraw:(AnnibaleMetalWork *)work why:(char *)why size:(size_t)size {
    (void)work; (void)why; (void)size; recorded++; return YES;
}
- (void)thumbWork:(AnnibaleMetalWork *)work index:(unsigned)index after:(BOOL)after {
    (void)work; (void)index; (void)after;
}
- (BOOL)syncDraw:(AnnibaleMetalWork *)work index:(unsigned)index sample:(BOOL)sample why:(char *)why size:(size_t)size {
    (void)work; (void)index; (void)sample; (void)why; (void)size; return YES;
}
#define pthread_mutex_unlock fixture_unlock
#include "submit-extract.inc"
''')
    for marker in ['- (void)waitUntilCompleted', '- (void)waitUntilScheduled']:
        blocks.append(extract(SOURCE / 'annibalemetal_commandbuffer.inc', marker))
    blocks.append('''
#undef pthread_mutex_unlock
@end
#define calloc fixture_calloc
#define pthread_create fixture_create
#include "completion-extract.inc"
#undef pthread_create
#undef calloc
#include "fixture-main.inc"
''')
    (folder / 'fixture.m').write_text('\n\n'.join(blocks) + '\n')
    for original, destination in [('annibalemetal_commandbuffer_submit.inc', 'submit-extract.inc'),
                                  ('annibalemetal_completion.inc', 'completion-extract.inc')]:
        text = (SOURCE / original).read_text()
        (folder / destination).write_text(text)
        EXTRACTS.append({'source': str(SOURCE / original), 'line': 1,
                         'marker': 'entire implementation', 'sha256': digest(text)})
    (folder / 'extracts.json').write_text(json.dumps(EXTRACTS, indent=2) + '\n')


def execute(folder, label, arguments, expected=0):
    try:
        result = subprocess.run(arguments, cwd=folder, capture_output=True, text=True, timeout=15)
        code, stdout, stderr = result.returncode, result.stdout, result.stderr
    except subprocess.TimeoutExpired as error:
        code = 'host-timeout'
        stdout = (error.stdout or b'').decode() if isinstance(error.stdout, bytes) else error.stdout or ''
        stderr = (error.stderr or b'').decode() if isinstance(error.stderr, bytes) else error.stderr or ''
    (folder / (label + '.stdout')).write_text(stdout)
    (folder / (label + '.stderr')).write_text(stderr)
    passed = code == 0 if expected == 0 else (
        isinstance(code, int) and code != 0 and expected in stderr)
    record = {'arguments': arguments, 'returncode': code, 'expected': expected,
              'passed': passed}
    (folder / (label + '.json')).write_text(json.dumps(record, indent=2) + '\n')
    print(label, code, flush=True)
    if not record['passed']:
        raise RuntimeError(label + ': ' + stdout[-1000:] + stderr[-2000:])
    return record


def build(folder, sanitizer='address,undefined'):
    binary = folder / ('fixture' if sanitizer != 'thread' else 'fixture-tsan')
    args = ['/usr/bin/xcrun', 'clang', '-fno-objc-arc', '-O1', '-g', '-Werror=return-type',
            '-Wno-deprecated-declarations', '-fsanitize=' + sanitizer,
            '-I' + str(SOURCE), '-I' + str(AIR),
            str(folder / 'fixture.m'), '-framework', 'Foundation', '-framework', 'Metal', '-o', str(binary)]
    record = execute(folder, binary.name + '-build', args)
    record['artifact'] = {'path': str(binary), 'sha256': hashlib.sha256(binary.read_bytes()).hexdigest()}
    return binary, record


def mutation(base, name, changes, scenario, diagnostic):
    folder = OUT / name
    folder.mkdir(exist_ok=True)
    for path in base.iterdir():
        if path.suffix in ['.m', '.h', '.inc']:
            subprocess.run(['cp', '-c', str(path), str(folder / path.name)], check=True)
    for filename, old, new in changes:
        path = folder / filename
        text = path.read_text()
        if old not in text:
            raise RuntimeError(name + ': missing marker')
        path.write_text(text.replace(old, new, 1))
    binary, compilation = build(folder)
    run = execute(folder, 'mutation-run', [str(binary), scenario], expected=diagnostic)
    return {'name': name, 'scenario': scenario, 'compile': compilation, 'run': run}


def prepare_phase_control(folder, nonatomic):
    """Make a separate, deterministically racy control from the exact extracts."""
    nonatomic.mkdir()
    for path in folder.iterdir():
        if path.suffix in ['.m', '.inc', '.h']:
            shutil.copyfile(path, nonatomic / path.name)
    # Some Darwin TSan runtimes omit mixed atomic/non-atomic conflicts, and a
    # free-running reader can finish before the writer is scheduled. Make both
    # phase accesses plain in this private copy and rendezvous immediately
    # after the first plain store. The relaxed control flags coordinate the
    # test schedule but deliberately do not order the ordinary _phase access.
    helper = '''
static unsigned phase_race_store_ready, phase_race_read_done;
static void fixture_phase_after_store(void) {
    if (__atomic_load_n(&phase_race_store_ready, __ATOMIC_RELAXED) != 0) return;
    __atomic_store_n(&phase_race_store_ready, 1, __ATOMIC_RELAXED);
    uint64_t deadline = rw_now_us() + 2500000;
    while (__atomic_load_n(&phase_race_read_done, __ATOMIC_RELAXED) == 0 &&
           rw_now_us() < deadline) pause_ms(1);
    if (__atomic_load_n(&phase_race_read_done, __ATOMIC_RELAXED) == 0) {
        fputs("phase race control reader did not reach the ordinary load\\n", stderr);
        abort();
    }
}
'''
    fixture = nonatomic / 'fixture.m'
    fixture_text = fixture.read_text()
    include = '#include "fixture-prefix.h"\n'
    if fixture_text.count(include) != 1:
        raise RuntimeError('the fixture prefix was not included exactly once')
    fixture.write_text(fixture_text.replace(include, include + helper, 1))

    changed = {}
    for filename in ['fixture.m', 'completion-extract.inc', 'submit-extract.inc']:
        path = nonatomic / filename
        text = path.read_text()
        text, stores = re.subn(r'__atomic_store_n\(&(_phase), ([^\n;]+), __ATOMIC_RELEASE\);',
                               r'\1 = \2; fixture_phase_after_store();', text)
        if filename == 'fixture.m':
            observer = '- (unsigned)fixturePhase { return __atomic_load_n(&_phase, __ATOMIC_ACQUIRE); }'
            if text.count(observer) != 1:
                raise RuntimeError('the concurrent phase reader was not extracted exactly once')
            text = text.replace(observer, '- (unsigned)fixturePhase { return _phase; }')
        changed[filename] = stores
        path.write_text(text)
    main = nonatomic / 'fixture-main.inc'
    main_text = main.read_text()
    observer = '''    __atomic_store_n(&phase_sampled, 1, __ATOMIC_RELAXED);
    unsigned current;
    do {
        current = phase(buffer);
    } while (current == RW_CB_PHASE_RECORDING);'''
    controlled_observer = '''    __atomic_store_n(&phase_sampled, 1, __ATOMIC_RELAXED);
    uint64_t deadline = rw_now_us() + 2500000;
    while (__atomic_load_n(&phase_race_store_ready, __ATOMIC_RELAXED) == 0 &&
           rw_now_us() < deadline) pause_ms(1);
    require(__atomic_load_n(&phase_race_store_ready, __ATOMIC_RELAXED) != 0,
            "negative control writer reached the ordinary phase store");
    unsigned current = phase(buffer);
    __atomic_store_n(&phase_race_read_done, 1, __ATOMIC_RELAXED);'''
    if main_text.count(observer) != 1:
        raise RuntimeError('the isolated phase observer was not extracted exactly once')
    main.write_text(main_text.replace(observer, controlled_observer, 1))
    if not changed['completion-extract.inc'] or not changed['submit-extract.inc']:
        raise RuntimeError('missing phase mutation: ' + str(changed))
    return changed


def main():
    folder = OUT / 'candidate'
    prepare(folder)
    binary, compilation = build(folder)
    scenarios = ['normal', 'error', 'error-timeout', 'timeout', 'legacy-error', 'legacy-timeout', 'legacy-gpu-timeout',
                 'oom', 'worker-failure', 'interleave', 'clear-timeout', 'uncommitted', 'resources', 'phase',
                 'rotation-failure', 'enqueue-status', 'handler-before-wait']
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(lambda name: execute(folder, name, [str(binary), name]), scenarios))
    summary = {'compile': compilation, 'scenarios': dict(zip(scenarios, results))}
    (OUT / 'results.json').write_text(json.dumps(summary, indent=2) + '\n')
    snapshot = '''\t\t/* Retain this submission before another commit or finish changes pending. */
\t\tif (mesa.fence_take != NULL) {
\t\t\tsubmission_fence = mesa.fence_take([[_queue device] mesaDevice]);
\t\t}
'''
    late = '\tpthread_mutex_unlock(&rw_commit_lock);\n\t/* and only then the handlers'
    added = late.replace('\n\t/*', '\n' + snapshot + '\t/*')
    mutations = [
        ('take-after-unlock', [('submit-extract.inc', snapshot, ''), ('submit-extract.inc', late, added)],
         'clear-timeout', 'FAIL A still waits on its own earlier fence'),
        ('skip-failed-work', [('completion-extract.inc', 'item->fence = fence;', 'item->fence = _failed ? NULL : fence;')],
         'error', 'FAIL completion waits on submitted work'),
        ('oom-direct-finish', [('completion-extract.inc', '[buffer annibaleCompleteWithFence:fence commit:commit queued:rw_now_us()];',
                               '__atomic_store_n(&_status, RW_CB_COMPLETED, __ATOMIC_RELEASE); __atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE);')],
         'oom', 'FAIL allocation or worker failure waits for GPU'),
        ('ignore-worker-failure', [('completion-extract.inc', 'item == NULL || !worker_ready', 'item == NULL')],
         'worker-failure', 'FAIL allocation or worker failure waits for GPU'),
        ('overwrite-original-error', [('completion-extract.inc', 'if (_error == nil)', 'if (YES)')],
         'error-timeout', 'FAIL original error survives fence timeout'),
        ('finish-uncommitted', [('fixture.m', '[self annibaleAwaitPhase:RW_CB_PHASE_FINISHED];',
                                 'if (__atomic_load_n(&_phase, __ATOMIC_ACQUIRE) == RW_CB_PHASE_RECORDING) '
                                 '{ __atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE); return; } '
                                 '[self annibaleAwaitPhase:RW_CB_PHASE_FINISHED];')],
         'uncommitted', 'FAIL waits hold until the buffer is committed'),
        ('silent-schedule', [('completion-extract.inc',
                              '__atomic_store_n(&_phase, phase, __ATOMIC_RELEASE);\n\t\t\t}\n\t\t\tpthread_cond_broadcast(&rw_completion_done);',
                              '__atomic_store_n(&_phase, phase, __ATOMIC_RELEASE);\n\t\t\t}')],
         'uncommitted', 'FAIL scheduled wait returns while the GPU still works'),
        ('wake-before-handler', [('completion-extract.inc',
                                  'if (!defer_finish) {\n\t\t__atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE);\n\t}',
                                  '__atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE);')],
         'handler-before-wait', 'FAIL waitUntilCompleted waits for completed handlers'),
    ]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        summary['mutations'] = list(pool.map(lambda args: mutation(folder, *args), mutations))
    tsan, compilation = build(folder, 'thread')
    summary['thread_sanitizer'] = {'compile': compilation,
                                    'run': execute(folder, 'phase-tsan', [str(tsan), 'phase']),
                                    'handler_order': execute(folder, 'handler-before-wait-tsan',
                                                             [str(tsan), 'handler-before-wait'])}
    nonatomic = OUT / 'phase-nonatomic'
    changed = prepare_phase_control(folder, nonatomic)
    summary['phase_store_mutations'] = changed
    tsan, compilation = build(nonatomic, 'thread')
    summary['thread_sanitizer_mutation'] = {'compile': compilation,
                                            'run': execute(nonatomic, 'phase-tsan', [str(tsan), 'phase'],
                                                           expected='WARNING: ThreadSanitizer: data race')}
    summary['passed'] = True
    (OUT / 'results.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
