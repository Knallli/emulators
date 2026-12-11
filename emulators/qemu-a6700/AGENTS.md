# ILCE-6700 (sony-a6700) agent instructions

Applies to work on `emulators/qemu-a6700/` (this repository, `AlphaPrism-dev/emulators`) and on
`tools/research/a6700_*.py`, `docs/a6700-cp/`, `docs/A6700_*.md`, `docs/map/qemu-a6700.md` and the
a6700 evidence records, which live in `AlphaPrism-dev/prism-research`. Every `docs/`, `tools/`,
`tests/` and `artifacts/` path below is relative to the prism-research checkout; clone both
repositories side by side (`prism-research/` and `emulators/`) and run the tools from
prism-research. Its root file `AGENTS.MD` (uppercase) applies too. Where a rule here conflicts with
it, that file wins and this file needs fixing.

Tests that need only this directory (patch scripts on synthetic QEMU files, source-contract checks,
the panel) are in `emulators/qemu-a6700/tests/`: `python -m unittest discover -s emulators/qemu-a6700/tests`.
Tests that also need the research tools stay in prism-research.

Machine code, QEMU patches, plugins and the panel change here; runners, tests, records and the
knowledge map change in prism-research. A change that spans both is two linked pull requests:
merge the emulators one first, then the prism-research one that cites its commit.

Start with [docs/A6700_SESSION_SETUP.md](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/A6700_SESSION_SETUP.md) (checklist,
Ghidra ports, strmap, probe conventions, parallel agents) and
[docs/a6700-cp/NEXT_SESSION.md](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/a6700-cp/NEXT_SESSION.md) (current frontier). Run
`python -m tools.research.a6700_preflight` first (QEMU binary age, running QEMU, Ghidra ports).

Labels in every claim: **[O]** observed, **[I]** inference, **[A]** assumption, **[U]** unknown,
**[O-neg]** negative observation. Keep them apart in records.

## 1. Scope and safety

- Full tool index with every invocation: [docs/A6700_TOOLS.md](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/A6700_TOOLS.md).
  Core tools (`venv/bin/python -m tools.research.<name>`): `a6700_run` (QEMU runner; the observer-free run
  for stop claims), `a6700_cp_run` (CP runner, same gates), `a6700_preflight`, `a6700_strmap`, `a6700_calls`,
  `a6700_disasm`, `a6700_address_map` (THE address conversion), `knowledge_map` (`query <term>`), `gdb_rsp` (observer).
- Simulator work is host-only: no camera, USB, SD, service mode, `/dev/mem`, or firmware write.
  The root standing authorizations cover the camera, not the simulator.
- Firmware captures and `artifacts/` are inputs; never edit them. Each run gets a fresh qcow2
  overlay; never boot the base image or reuse an overlay.
- A claim that execution stops, blocks or idles needs one observer-free run first (E9211,
  E9342): `a6700_run` (or `a6700_cp_run`) with no gdbstub, `-S`, single-stepping, `--trace-int`
  or HMP sampling. Label every other probe an observer: gdb (`gdb_rsp.py`), HMP `stop`/`xp`,
  TCG trace, `artifacts/a6700-boot/analysis/hwtimer_probe.py` (untrusted for stop claims).
- Silence after a marker is not an idle or looping CP: say [U] unless a PC or queue observation shows it.
- Never sample the early window (guest about 4.5 s) with HMP `stop` + `xp`.
- Unsafe guest reads: `cat /proc/osal/minfo` (oopses the kernel), `/proc/udm/dmm_global_que`
  (dequeues on read), any write to `/proc/udm/dmm_log`. Full list in setup section 3.

## 2. Run discipline

- End runs at gates, not long timeouts: `a6700_run` and `a6700_cp_run` take `--stop-on-uart`,
  `--fail-on-uart` (repeatable), `--stall-after S` and `--max-wall S` (backstop); the link harness
  passes them with `--ap-extra`/`--cp-extra`. The CP prints nothing on `cp-uart.log` yet, so its
  `--stall-after` is a wall gate.
- Use event-driven stops (UART marker, breakpoint hit, quiescence), never a guessed sleep.
- AP runs start from the snapshot ladder (auto in runctl mode); `--cold` only when the boot itself is
  under test, with the reason in the record. Lockstep co-sims (`a6700_link_harness --timebase
  lockstep`) start from the latest matching pair rung (E9413, auto); save one per QEMU build
  (details: [setup 5.1](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/A6700_SESSION_SETUP.md)).
- Deterministic cold boots (E9463): binaries with `patch_icount_det.py` (`bins/current` is
  `det-b69f3fc7`) give identical cold and loaded runs, so a mismatch is a finding. Runners pin
  `-rtc base=2026-01-01T00:00:00,clock=vm`; the RTC base is part of every snapshot and pair identity.
- A ladder build can be non-canonical (E9431): after each build check `boot-uart` icount 145,058,138.
- Rolling rungs: `--pair-save-every` (E9517); rebuilt binary: `A6700_REBIND_QEMU`/`_CP_ARGS` (E9551).
- One run per question, no routine repeats or controls. Start detached with `--max-wall S`, stop with SIGTERM.
- One QEMU-owning agent per run directory and per gdb port. Free ports come from
  `free_gdb_port()`, never a hardcoded `-s` or 1234.
- Kill only your own QEMU, never by name or pattern. Ad-hoc scripts: `a6700_run._detach_kwargs()`
  and `a6700_run.terminate_tree(proc)` in `finally`. Stop a runner with SIGTERM (it then stops its
  QEMU); SIGKILL on a runner orphans QEMU. After each run, verify with `ps`.
- Host RAM is not a blocker: full guest RAM, parallel QEMU is fine; never shorten or memory-limit a run.
- Short run-directory names (AF_UNIX limit about 104 bytes), `-serial file:`, bounded logs, about 6 GiB
  free, no gdb single-stepping over hot breakpoints: [setup 5.1](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/A6700_SESSION_SETUP.md).
- Build in your own tree, never the shared one (parallel ninja runs corrupt it). QEMU 11.1.4 is the
  default (`bins/current`, E9460); 10.0.0 trees are frozen. Rerun `sh emulators/qemu-a6700/build_qemu.sh
  ~/qemu-a6700-build/qemu-11.1.4 <private dir>` (the script lists the trees it finds and locates the base tree itself); a copied tree needs a fresh `build/` (its build.ninja
  points at the donor's sources, E9605). Run with `QBIN=<path>`. Confirm a new property
  (`strings $QBIN | rg '<name>'`); a run against an old binary is no receipt for new code.
- Record the exact command, QEMU SHA-256, machine options and `summary.json` per run. Preserve
  failed runs; never overwrite a run directory.

## 3. Emulator contract rules (`sony-a6700.c`)

- A new contract is an opt-in property, default off, until it is a pure hardware model (section 10). With
  the flag off, the boot must still stop at the same head as before (the regression control, e.g. `r32-ctl`, E9338).
- ACK-only and fail-closed. Match exact words: pid, length, dst, src, type, `w1`, `w2`. A
  neighbouring or mixed word refuses. Refusal is a stop, not a guess.
- Only a sender that is decoded as send-only (NULL reply, no wait) may be acked. Decode the
  sender first and cite its address.
- Never fabricate a reply for a reply-required row or a hardware-dependent status (E9339, E9341):
  no zero reply until the handler's status is decided. Record the reply contract and stop.
- Sequence rows: accept exactly the expected sequence word. Do not accept a range or
  an increasing family (E9326).
- Row handler order: match, then act. The action stays out of `need_msg`. Keep an ack bound and
  a default-off property check.
- The CP ring has 62 slots and wraps. Count heads across the wrap; a second-lap head is not the
  first-lap head (E9320 head-index offset).
- Write the expected next row (pid, length, w1, sender) into the record before the run, then
  compare it with the receipt.
- Time-base models (timer, sync, V-period): before the first run, read how the firmware computes the value
  it writes (for a timer: `latch + k * interval`, a compare value, not a delay) and which period it expects
  (the timing records in rung RAM, `a6700_ram --words`), and take both from there. A contract error in either
  only shows in the firmware's reaction and costs whole runs (F-196, E9767: `cp-camv-sync` needed three runs).

## 4. Reverse-engineering workflow and 5. Evidence and map discipline

Full rules (strmap first, shared Ghidra MCP limits, address conversion, evidence IDs, records, map
edits) are in [docs/AGENT_RULES_RE_EVIDENCE.md](docs/AGENT_RULES_RE_EVIDENCE.md) and bind like this
file. Short form: look up a subject with `knowledge_map query <term>` first; Ghidra is read-only and
shared (never `save_all_programs`); zero xrefs is not absence; E-record only for a new build/run,
a contract change or a retraction; preserve failed receipts.

## 6. Testing

- Test only what is meaningful (a parser, a row predicate, a contract refusal), not one per change.
- No Python twins of C logic, no pins of constants or description strings (729bccbd removed
  those for the cp-adf rows).
- Focused run: `venv/bin/python -m unittest discover -s tests -p 'test_a6700_*.py' -q`. One module:
  `venv/bin/python -m unittest tests.test_a6700_<name> -q`. Real-QEMU receipt tests run only with
  `A6700_QEMU_TESTS=1`.
- Never run the full suite; run only the focused modules for the change (`unittest discover`
  only with a narrow `-p`).
- Generated fixtures go under `artifacts/tests/`.

## 7. Cross-platform

- Linux, macOS and Windows are equal. Windows interpreter: `.\venv\Scripts\python.exe`;
  macOS/Linux: `venv/bin/python`. Run modules from the repository root with `python -m`.
- No `sed -i` in Bash edits (BSD sed on macOS). Use the Edit tool, or Write for whole files.
- POSIX-only calls (`killpg`, `start_new_session`, AF_UNIX) need a Windows fallback or an explicit
  skip reason; check touched code before committing.
- The root file is `AGENTS.MD` (case matters on Linux); add no second root file.

## 8. Work division and commits

- The orchestrator owns scope and risk, and owns the shared files: `sony-a6700.c`,
  `tools/research/a6700_run.py`, `tools/research/gdb_rsp.py`, `emulators/qemu-a6700/`, the
  shared toml and the Ghidra servers. Workers propose diffs for those files.
- Hand a worker a whole goal with its files named; it reports run directories, pids and reports.
- Do not stop as "unresolved": switch approach; stop after 3+ different approaches, naming the
  single missing fact and the cheapest way to get it.
- Keep output bounded (`| head`, `cut -c1-240`); never `cat` a whole record.
- Commit with explicit paths only: `git commit -m "..." -- <paths>`. Never stage another agent's
  files, artifacts, or `docs/map/index.json` unless you regenerated it. Check `git diff --stat`.
- Size cap: keep this file under 12,288 bytes (`wc -c`). Move history to `docs/archives/`.

## 9. Hardware waits: emulate the device

- A hardware wait (register poll, missing interrupt, stuck status bit) needs a device model, not a
  documented stall: decode the driver, model its register contract, cite the driver address. Sensor
  and lens use a host-side source. Every model is fail-closed and labelled (default per section 10)
  [O]/[I]/[A]; no canned replies or fabricated status; a software wait is not a device wait.
  Full text: [setup 5.1](https://github.com/AlphaPrism-dev/prism-research/blob/main/docs/A6700_SESSION_SETUP.md).

## 10. Default-on hardware models (owner decision 2026-12-08, E9605; ILCE-6700 only)

- Pure hardware models (behaviour derived from the firmware's own register accesses: `gpe-*`, `hwtimer-irq`,
  `sysv-clock`, `adc-complete`, `gpio-model`, `pcie-ep`, `pciedma*`, `ldec`, `cp-link-*` transport, `cp-gpe`,
  `cp-ospi-model`, `cp-vph-*`, `cp-hs-latch`, ...) are default ON; `=off` is the flag-off control (E9211 applies).
- Stand-ins, host-made replies, PROBE/LOOKAHEAD, debug/trace, boot-mode alternatives (`cp-loader*`, `cp-dma330`)
  and input-bound options stay opt-in, default off. Classification: `tests/test_a6700_default_on.py`.
- Early-phase rule (owner decision 2026-12-10): a new hardware model needs one firmware-derived contract, not
  repeated proof, and is integrated default ON at once (with `=off`). Revert when the emulator matures.
- A defaulted option whose prerequisite is absent stays inert (one log line); an explicit `=on` still refuses.
- Rungs saved before a flip load through their `layout-rebind.json`.
- Keep a model change layout-neutral (E9771, F-206): output derived from saved state needs no new struct
  field or qdev property (either one makes every pinned rung refuse); use a file-scope variable. A new
  default-on option is still "not inert" for older rungs: load them with
  `A6700_REBIND_QEMU=<rung qemu sha256>`, then save and pin a new rung.
- Option groups (`a6700_options.json`), `models=verified|none`, the `a6700-options:` start line and the
  subsection rule for opt-in state (E2): README.md "Option groups and snapshot subsections".
