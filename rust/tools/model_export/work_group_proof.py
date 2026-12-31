"""Show that a QCOM kernel call gives the same bits for every work group size.

Needs clang 18 on x86-64 Linux; never needed on the device. Three independent parts:

1. machine_code(): the compiled A630 binary holds only per-item instructions and declares a branch stack
   deep enough for a wave whose items take different paths. Encodings and the branch stack definition are
   from Mesa (src/freedreno/isa/ir3-cat*.xml, src/freedreno/ir3/ir3_reconvergence.c).
2. run_call(): the kernel's own OpenCL source runs on this PC for every work item. We instrument loads
   and stores before optimization, including wide vectors ignored by ThreadSanitizer. No byte may be
   written by two items, no item may read a byte another item writes, and everything stays inside its view.
   A work group function does not link, so it cannot pass.
3. same_answer(): a kernel that replaces another one leaves the same bytes in every buffer. Each work item is a
   fibre, so a work group really waits at its barriers and shares its local memory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

HARNESS = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
typedef int int2 __attribute__((ext_vector_type(2)));
typedef float float2 __attribute__((ext_vector_type(2)));
typedef float float4 __attribute__((ext_vector_type(4)));
typedef struct { uint8_t *base; int64_t bytes; int width, height, pitch, element; } View;
#include "views.h"  /* VIEWS, view table, TOTAL[3], call(), arena size */
static uint8_t *arena; static uint32_t *owner; static uint32_t item; static int pass; static size_t gid[3];
static uint64_t bad_race, bad_read, bad_range, writes, reads;
static void access_(const uint8_t *p, int n, int write) {
  if ((uintptr_t)p - (uintptr_t)arena > ARENA - n) { bad_range++; return; }
  int inside = 0;
  for (int i = 0; i < VIEWS && !inside; i++) inside = p >= view[i].base && p + n <= view[i].base + view[i].bytes;
  if (!inside) { bad_range++; return; }
  for (int64_t a = p - arena, end = a + n; a < end; a++) {
    if (write) { if (!pass) { if (owner[a] && owner[a] != item) bad_race++; owner[a] = item; writes++; } }
    else { if (pass && owner[a] && owner[a] != item) bad_read++; reads++; }
  }
}
void trace1(const uint8_t *p, int n, int write) { access_(p, n, write); }
void trace2(const uint8_t *p, int n, int write) { access_(p, n, write); }
size_t _Z13get_global_idj(unsigned d) { return d < 3 ? gid[d] : 0; }
void *__translate_sampler_initializer(int v) { return (void *)(intptr_t)v; }
static uint8_t *texel(View *v, int2 c) {
  return c.x < 0 || c.y < 0 || c.x >= v->width || c.y >= v->height ? 0 : v->base + (int64_t)c.y * v->pitch + (int64_t)c.x * 4 * v->element;
}
#define TYPED(f) if (v->element == 2) { _Float16 *t = (_Float16 *)p; f } else { float *t = (float *)p; f }
float4 _Z11read_imagef14ocl_image2d_ro11ocl_samplerDv2_i(View *v, void *smp, int2 c) {
  uint8_t *p = texel(v, c); float4 r = 0; if (!p) return r;  /* CLK_ADDRESS_CLAMP: border colour */
  access_(p, 4 * v->element, 0); TYPED(r = ((float4){t[0], t[1], t[2], t[3]});) return r;
}
void _Z12write_imagef14ocl_image2d_woDv2_iDv4_f(View *v, int2 c, float4 x) {
  uint8_t *p = texel(v, c); if (!p) { bad_range++; return; }
  access_(p, 4 * v->element, 1); TYPED(t[0] = x.x; t[1] = x.y; t[2] = x.z; t[3] = x.w;)
}
#define MATH(f) float _Z##f(float x)
MATH(5truncf) { return truncf(x); } MATH(4sqrtf) { return sqrtf(x); } MATH(4exp2f) { return exp2f(x); }
MATH(4log2f) { return log2f(x); } MATH(3sinf) { return sinf(x); } MATH(3expf) { return expf(x); }
static void fill(void) {  /* finite floats and halves of both signs: the high byte of each half word leaves out 0x40 */
  uint64_t s = 88172645463325252ull; memset(arena, 0, ARENA);
  for (int i = 0; i < VIEWS; i++) for (int64_t a = view[i].base - arena, e = a + view[i].bytes; a < e; a++) {
    s ^= s << 13; s ^= s >> 7; s ^= s << 17; arena[a] = a & 1 ? s & 0xbf : s; }
}
#ifdef GROUPS
#include <ucontext.h>
static ucontext_t host, lane[1024]; static int now, group, left; static char stacks[1024][65536];
size_t _Z12get_local_idj(unsigned d) { return d ? 0 : now; }
size_t _Z12get_group_idj(unsigned d) { return d ? 0 : group; }
void _Z7barrierj(unsigned flags) { swapcontext(&lane[now], &host); }
static void enter(void) { call(); left--; }
int main(int argc, char **argv) {  /* all items of a group run to the next barrier, then all go on: argv[2] = 1 backwards */
  const int size = GROUPS, back = atoi(argv[2]);
  arena = aligned_alloc(4096, (ARENA + 4095) / 4096 * 4096); owner = calloc(ARENA, 4); bind(arena); fill();
  for (uint64_t n = (uint64_t)TOTAL[0] * TOTAL[1] * TOTAL[2] / size, k = 0; k < n; k++) {
    group = back ? n - 1 - k : k; left = size;
    for (int first = 1; left; first = 0) {
      if (!first && left != size) return 3;  /* some items ended at a barrier of the others */
      for (int j = 0; j < size; j++) {
        now = back ? size - 1 - j : j; uint64_t i = (uint64_t)group * size + now; item = i + 1;
        gid[0] = i % TOTAL[0]; gid[1] = i / TOTAL[0] % TOTAL[1]; gid[2] = i / TOTAL[0] / TOTAL[1];
        if (first) { getcontext(&lane[now]); lane[now].uc_stack.ss_sp = stacks[now]; lane[now].uc_stack.ss_size = 65536;
                     lane[now].uc_link = &host; makecontext(&lane[now], enter, 0); }
        swapcontext(&host, &lane[now]);
      }
    }
  }
  FILE *f = fopen(argv[1], "wb"); return bad_race || bad_range || !f || fwrite(arena, 1, ARENA, f) != ARENA || fclose(f);
}
#else
int main(void) {
  arena = aligned_alloc(4096, (ARENA + 4095) / 4096 * 4096); owner = calloc(ARENA, 4); bind(arena);
  uint8_t *first = malloc(ARENA);
  uint64_t n = (uint64_t)TOTAL[0] * TOTAL[1] * TOTAL[2], step = 1;
  for (uint64_t k = n * 5 / 8 | 1; k; k += 2) { uint64_t a = k, b = n; while (b) { uint64_t t = a % b; a = b; b = t; } if (a == 1) { step = k; break; } }
  for (pass = 0; pass < 2; pass++) {  /* second pass: another order of the items, same start contents */
    fill();
    for (uint64_t k = 0; k < n; k++) {
      uint64_t i = pass ? (n - 1 - k) * (step % n ? step % n : 1) % n : k;
      item = i + 1; gid[0] = i % TOTAL[0]; gid[1] = i / TOTAL[0] % TOTAL[1]; gid[2] = i / TOTAL[0] / TOTAL[1]; call();
    }
    if (!pass) memcpy(first, arena, ARENA);
  }
  printf("{\"items\":%lu,\"written\":%lu,\"read\":%lu,\"shared_writes\":%lu,\"foreign_reads\":%lu,\"outside_view\":%lu,\"order_changes_result\":%d}\n",
         n, writes, reads, bad_race, bad_read, bad_range, memcmp(first, arena, ARENA) != 0);
}
#endif
"""


def word(blob: bytes, offset: int) -> int:
    return struct.unpack_from("<I", blob, offset)[0]


def machine_code(binary: bytes) -> dict:
    """Instruction check and branch stack need of one compiled kernel."""
    start, size = word(binary, 0xc0), word(binary, 0x100)
    code = struct.unpack(f"<{size // 8}Q", binary[start:start + size // 8 * 8])
    foreign: list[str] = []
    target, leaders, end = {}, {0}, None
    for i, w in enumerate(code):
        category, jump = w >> 61, i + struct.unpack("<i", struct.pack("<I", w & 0xffffffff))[0]
        if category == 0:
            op = (w >> 55 & 15) | (w >> 49 & 1) << 4
            if op == 1 and (w >> 37 & 7) in (0, 1, 2):  # br, brao, braa: each item decides for itself
                target[i], leaders = ("br", jump), leaders | {jump, i + 1}
            elif op == 2:
                target[i], leaders = ("jump", jump), leaders | {jump, i + 1}
            elif op == 6:
                target[i], end = ("end", 0), i if end is None else end
                break
            elif op != 0:
                foreign.append(f"flow {op} at {i}")
        elif category == 5 and (w >> 54 & 31) != 0:  # isam reads a texel by its integer coordinate
            foreign.append(f"texture {w >> 54 & 31} at {i}")
        elif category == 6:
            op = w >> 54 & 31  # ldg, ldp, stg, stp, and stib for image writes
            if op not in (0, 2, 3, 5) or op == 0 and not w & 1 and (w >> 14 & 63 != 29 or w >> 52 & 3 != 2):
                foreign.append(f"memory {op} at {i}")
        elif category == 7:
            foreign.append(f"barrier at {i}")
        elif category in (1, 2, 3, 4) and 192 <= (w >> 32 & 255) < 224:
            foreign.append(f"register shared by the wave at {i}")
    if end is None:
        raise ValueError("no end instruction")

    starts = sorted(x for x in leaders if x <= end)
    index = {x: i for i, x in enumerate(starts)}
    follow, branches = [], []
    for i, x in enumerate(starts):
        last = (starts[i + 1] if i + 1 < len(starts) else end + 1) - 1
        kind, to = target.get(last, ("", 0))
        follow.append({"br": [index.get(to), i + 1], "jump": [index.get(to)], "end": []}.get(kind, [i + 1]))
        if kind == "br" and index[to] != i + 1:
            branches.append(i)
    # ir3_calc_reconvergence(): the later side of a divergent branch parks items until the wave gets there, a
    # jump over such a point parks at its own target, and the branch stack holds all points open at once.
    # Every branch counts as divergent, which can only raise the need.
    first: dict[int, int] = {}
    work = []
    for i in branches:
        late = max(follow[i])
        first[late] = min(first.get(late, i), i)
        work.append(late)
    ahead = [(i, t) for i, targets in enumerate(follow) for t in targets if t > i + 1]
    back = [(t, i) for i, targets in enumerate(follow) for t in targets if t <= i]
    while work:
        point = work.pop()
        while longer := [top - 1 for top, tail in back if top - 1 < first[point] <= tail + 1 and tail < point]:
            first[point] = min(longer)
        for i, t in ahead:
            if first[point] < i < point < t and first.get(t, len(starts)) > i:
                first[t] = i
                work.append(t)
    unmarked = [starts[p] for p in first if not code[starts[p]] >> 59 & 1]  # the (jp) flag of Mesa's ir3-cat0.xml
    if unmarked:
        raise ValueError(f"control flow was not understood: no (jp) at {unmarked}")
    need = max((sum(a <= i < p for p, a in first.items()) for i in range(len(starts))), default=0)
    return {"foreign": foreign, "branch_stack_need": need,
            "branch_stack": word(binary, word(binary, 0x110) + 0x108) // 2 * 2}  # the runtime sets it in pairs, rounded down


def trace_ir(ir: str) -> str:
    """Instrument Clang 18 OpenCL IR. Preserve the access width, even for float8 and float16.

    With -ffake-address-space-map, 1 is global, 2 constant and unqualified pointers are
    private (including spills of global pointers). Images are traced in their C helpers.
    Reject unfamiliar memory operations rather than silently dropping them.
    """
    out = []
    sizes = {"i8": 1, "i16": 2, "half": 2, "i32": 4, "float": 4, "i64": 8, "double": 8}
    if "ptr addrspace(" not in ir:
        raise ValueError("no OpenCL address spaces")
    for line in ir.splitlines():
        if re.search(r"\b(?:atomicrmw|cmpxchg|atomic|addrspacecast)\b|addrspace\(3\)|@llvm\.(?:masked|vp\.)", line):
            raise ValueError(line[:200])
        if "@llvm.mem" in line and "ptr addrspace(" in line:
            raise ValueError(line[:200])
        op = re.match(r"\s*(?:%\d+ = )?(load|store) (?:volatile )?", line)
        if op and ", ptr addrspace(" in line:
            addr = re.search(r", ptr addrspace\(([12])\) (%\d+)(?:,|$)", line)
            typ = re.match(r"(?:<(\d+) x (\w+)>|(\w+))(?=[, ])", line[op.end():])
            if not addr or not typ or (typ[2] or typ[3]) not in sizes:
                raise ValueError(line[:200])
            width = int(typ[1] or 1) * sizes[typ[2] or typ[3]]
            out.append(f"  call void @trace{addr[1]}(ptr addrspace({addr[1]}) {addr[2]}, i32 {width}, i32 {int(op[1] == 'store')})")
        out.append(line)
    out.extend(f"declare void @trace{i}(ptr addrspace({i}), i32, i32)" for i in (1, 2))
    return "\n".join(out) + "\n"


def layout(graph: dict, call: dict) -> str | None:
    """views.h: the memory of one call, None for arguments the harness does not know."""
    kernel = graph["kernels"][call["kernel"]]
    views = [graph["views"][v] for v in call["views"]]
    base, size = {}, 4096
    for v in views:
        if v["allocation"] not in base:
            base[v["allocation"]] = size
            size += (graph["allocations"][v["allocation"]]["bytes"] + 8191) // 4096 * 4096
    if any(len(a) != 1 for a in kernel["arguments"]) or call["scalars"]:
        return None
    total = [int(g * n) for g, n in zip(call["global"], call["local"], strict=True)]
    names, rows = [], []
    for i, (v, (a,)) in enumerate(zip(views, kernel["arguments"], strict=True)):
        shape = [a[k] for k in ("width", "height", "pitch", "element_bytes")] if a["kind"] == "image" else [0] * 4
        rows.append(f"view[{i}]=(View){{a+{base[v['allocation']] + v['offset']}LL,{v['bytes']}LL,{','.join(map(str, shape))}}};")
        names.append(f"&view[{i}]" if a["kind"] == "image" else f"view[{i}].base")
    return (f"#define VIEWS {len(views)}\n#define ARENA {size}LL\nstatic View view[VIEWS];\n"
            f"static const uint64_t TOTAL[3]={{{','.join(map(str, total))}}};\nstatic void bind(uint8_t*a){{{''.join(rows)}}}\n"
            f"void {kernel['name']}({','.join(['void*'] * len(views))});\nstatic void call(void){{{kernel['name']}({','.join(names)});}}\n")


def run_call(graph: dict, call: dict, source: str) -> dict:
    """Run every work item of one call from its OpenCL source and report who touches which byte."""
    header = layout(graph, call)
    if header is None:
        return {"unsupported": "argument layout"}
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        (root / "views.h").write_text(header)
        (root / "harness.c").write_text(HARNESS)
        (root / "kernel.cl").write_text(source)
        build = [["clang", "-w", "-O0", "-mf16c", "-x", "cl", "-cl-std=CL1.2", "-Xclang", "-finclude-default-header",
                  "-Xclang", "-ffake-address-space-map", "-Xclang", "-disable-O0-optnone", "-ffp-contract=off",
                  "-target", "x86_64-linux-gnu", "-S", "-emit-llvm", "kernel.cl", "-o", "kernel.ll"],
                 ["clang", "-w", "-O1", "-mf16c", "-c", "traced.ll", "-o", "kernel.o"],
                 ["clang", "-Werror=unused-value", "-O2", "-mf16c", "-c", "harness.c", "-o", "harness.o"],
                 ["clang", "kernel.o", "harness.o", "-lm", "-o", "run"]]
        for command in build:
            result = subprocess.run(command, cwd=root, capture_output=True, text=True)
            if result.returncode:
                return {"unsupported": result.stderr[-600:]}
            if command[-1] == "kernel.ll":
                try:
                    (root / "traced.ll").write_text(trace_ir((root / "kernel.ll").read_text()))
                except ValueError as e:
                    return {"unsupported": str(e)}
        result = subprocess.run([str(root / "run")], capture_output=True, text=True)
        return json.loads(result.stdout) if result.returncode == 0 else {"unsupported": f"exit {result.returncode}"}


def same_answer(graph: dict, call: dict, source: str, new_graph: dict, new_call: dict, new_source: str) -> bool:
    """Whether two calls on the same views leave the same bytes everywhere, forwards and backwards."""
    found = set()
    for g, c, text in ((graph, call, source), (new_graph, new_call, new_source)):
        if c["views"] != call["views"] or (header := layout(g, c)) is None:
            return False
        size = c["local"][0] * c["local"][1] * c["local"][2]
        if not any(word in text for word in ("get_group_id", "get_local_id", "barrier(")):
            size = 1  # its items do not see their group: run_call() tells whether they are independent
        elif c["local"][1:] != [1, 1] or c["global"][1:] != [1, 1]:
            return False
        with tempfile.TemporaryDirectory() as temp:
            for name, content in (("views.h", header), ("harness.c", HARNESS), ("kernel.cl", text)):
                (Path(temp) / name).write_text(content)
            # exact IEEE rounding on both sides: no contraction
            for command in (["clang", "-w", "-O0", "-mf16c", "-ffp-contract=off", "-x", "cl", "-cl-std=CL1.2",
                             "-Xclang", "-finclude-default-header", "-target", "x86_64-linux-gnu", "-c", "kernel.cl", "-o", "kernel.o"],
                            ["clang", "-w", "-O2", "-mf16c", f"-DGROUPS={size}", "harness.c", "kernel.o", "-lm", "-o", "run"],
                            ["./run", "0", "0"], ["./run", "1", "1"]):
                subprocess.run(command, cwd=temp, check=True, capture_output=True)
            found |= {hashlib.sha256((Path(temp) / name).read_bytes()).digest() for name in "01"}
    return len(found) == 1


def prove(graph: dict, index: int, source: str, binary: bytes) -> list[str]:
    """Reasons why call `index` may not get another work group size; none means proven."""
    code = machine_code(binary)
    reasons = list(code["foreign"])
    if code["branch_stack_need"] > code["branch_stack"]:
        reasons.append(f"items that take different paths need a branch stack of {code['branch_stack_need']}, the binary declares {code['branch_stack']}")
    run = run_call(graph, graph["calls"][index], source)
    reasons += [f"{k}: {v}" for k, v in run.items() if v and k not in ("items", "written", "read")]
    if not reasons and not run["written"]:
        reasons.append("no write was seen")
    return reasons


TAGS = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static size_t gid[3]; size_t _Z13get_global_idj(unsigned d) { return gid[d]; }
float _Z5truncf(float x) { return __builtin_truncf(x); }
#define EACH(x, y, call) for (gid[1] = 0; gid[1] < y; gid[1]++) for (gid[0] = 0; gid[0] < x; gid[0]++) call
enum { F = 196608 };
static uint32_t *tags(size_t n, uint32_t first) {
  uint32_t *p = aligned_alloc(64, (n * 4 + 63) / 64 * 64); for (size_t i = 0; i < n; i++) p[i] = first + i; return p; }
"""
SHIFT = r"""
int main(void) {
  uint32_t *q[2][2], *out[2][2], *tmp[2], *warped = tags(2 * F, 50 << 24);
  for (int cam = 0; cam < 2; cam++) { tmp[cam] = tags(5 * F, 60 << 24);
    for (int k = 0; k < 2; k++) { q[k][cam] = tags(5 * F, (10 + 10 * cam) << 24); out[k][cam] = tags(2 * F, 70 << 24); } }
  for (int frame = 0; frame < 7; frame++) {
    for (int i = 0; i < 2 * F; i++) warped[i] = ((80 + frame) << 24) + i;
    EACH(F, 1, k4(tmp[0], q[0][0], warped)); EACH(F, 1, k5(tmp[1], q[0][1], warped));
    EACH(327680, 1, k9(q[0][0], tmp[0])); EACH(327680, 1, k9(q[0][1], tmp[1]));
    EACH(49152, 2, k13(out[0][0], q[0][0])); EACH(49152, 2, k13(out[0][1], q[0][1]));
    EACH(F, 2, merged(out[1][0], out[1][1], q[1][0], q[1][1], warped));
    for (int cam = 0; cam < 2; cam++) if (memcmp(q[0][cam], q[1][cam], 5 * F * 4) || memcmp(out[0][cam], out[1][cam], 2 * F * 4)) return puts("queues differ"), 1;
  }
  return 0;
}
"""
WARP = r"""
int main(void) {
  uint32_t *frame = tags(2428928, 1 << 24), *a = tags(1382400, 0), *b = tags(1382400, 0);
  float m[][9] = {{.75f, 0, 132, 0, .75f, 113, 0, 0, 1}, {.75f, 0, 132.25f, 0, .75f, 113, 0, 0, 1}, {1, 0, -44, 0, 1, -100, 0, 0, 1},
                  {.7f, .01f, 90, -.01f, .8f, 10, 1e-5f, 2e-5f, 1}, {.75f, -0.f, 132, 0, .75f, 113, 0, 0, 1}};
  for (int k = 0; k < 5; k++) {
    memset(a, 255, 1382400 * 4); memset(b, 254, 1382400 * 4);
    EACH(480, 960, k0(a, m[k], frame)); EACH(ITEMS, 960, merged(b, m[k], frame));
    if (memcmp(a, b, 1382400 * 4)) return printf("matrix %d differs\n", k), 1;
  }
  return 0;
}
"""


def prove_merged(graph: dict, sources: list[str], name: str, source: str) -> list[str]:
    """Run the merged kernel and the calls it replaces on address tags instead of pixels.

    These kernels only move bytes, so equal tags at every address mean equal bytes for every picture and history.
    """
    kernels, program = {"cd210_shift_sample": ([4, 5, 9, 13], SHIFT), "dm_fixed_y": ([0], WARP.replace("ITEMS", "1440")),
                        "warp16": ([0], WARP.replace("ITEMS", "96"))}[name]
    parts = [(f"k{k}", graph["kernels"][k]["name"], sources[k]) for k in kernels] + [("merged", name, source)]
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        for part, function, text in parts:
            tagged = "".join(f"#define uchar{n} uint{n}\n" for n in ("", 4, 16))
            (root / f"{part}.cl").write_text(f"{tagged}#define {function} {part}\n#define quarter_to_even {part}_q\n{text}")
        (root / "main.c").write_text(TAGS + "".join(f"void {part}();\n" for part, _, _ in parts) + program)
        # exact IEEE single precision: no contraction, one rounding per operation
        build = [["clang", "-w", "-O2", "-ffp-contract=off", "-x", "cl", "-cl-std=CL1.2", "-Xclang", "-finclude-default-header",
                  "-target", "x86_64-linux-gnu", "-c", f"{part}.cl"] for part, _, _ in parts]
        for command in [*build, ["clang", "-w", "-O2", "main.c", *[f"{part}.o" for part, _, _ in parts], "-lm", "-o", "run"], [str(root / "run")]]:
            result = subprocess.run(command, cwd=root, capture_output=True, text=True)
            if result.returncode:
                return [(result.stdout + result.stderr)[-600:]]
    return []


def last_writers(graph: dict, frames: int = 2) -> list[tuple]:
    """Per read of a few frames: the call it belongs to and which calls wrote the bytes it sees."""
    # A call is named by what it writes, because the merged graph numbers its calls differently.
    def name(call: dict) -> tuple:
        return tuple(call["views"][:1]) if call["op"] == "kernel" else (call["destination"],)
    written: dict[int, list] = {}
    seen = []
    for _ in range(frames):
        for call in graph["calls"]:
            merged = call["op"] == "kernel" and graph["kernels"][call["kernel"]]["name"] == "cd210_shift_sample"
            views = call["views"] if call["op"] == "kernel" else [call["destination"], call["source"]]
            outs, ins = (views[:4], views[2:]) if merged else (views[:1], views[1:])
            for v in ins:
                a = graph["views"][v]
                seen.append((name(call), v, sorted({w for lo, hi, w in written.get(a["allocation"], [])
                                                  if lo < a["offset"] + a["bytes"] and a["offset"] < hi})))
            for v in outs:
                a = graph["views"][v]
                lo, hi = a["offset"], a["offset"] + a["bytes"]
                kept = []
                for x, y, w in written.get(a["allocation"], []):
                    kept += [(x, min(y, lo), w)] * (x < lo) + [(max(x, hi), y, w)] * (y > hi)
                written[a["allocation"]] = kept + [(lo, hi, v)]
    return seen


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path, help="directory with graph.json and kernel-*.cl/.bin")
    parser.add_argument("calls", type=int, nargs="*", help="default: every kernel call")
    args = parser.parse_args()
    graph = json.loads((args.bundle / "graph.json").read_text())
    failed = 0
    for i in args.calls or [i for i, call in enumerate(graph["calls"]) if call["op"] == "kernel"]:
        path = args.bundle / f"kernel-{graph['calls'][i]['kernel']}"
        reasons = prove(graph, i, path.with_suffix(".cl").read_text(), path.with_suffix(".bin").read_bytes())
        failed += bool(reasons)
        print(json.dumps({"call": i, "proven": not reasons, "reasons": reasons}), flush=True)
    sys.exit(bool(failed))


if __name__ == "__main__":
    main()
