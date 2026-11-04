# Lite1 Pick and Place Implementation Plan

> 历史设计/实施记录，保留当时决策。当前为 C++ SDK 3.1.0、同点 A 循环、无 TCP 偏置核验；当前操作和配置见 [文档索引](../../README.md)。

> **For agentic workers:** Use superpowers:executing-plans to implement this plan inline. The user requested the simplest implementation.

**Goal:** Teach A once and repeatedly move objects to B translated along base X, with an overhead waypoint at each end.

**Architecture:** One standalone example and one JSON configuration; no changes to the existing G5 package. Lazy hardware imports allow offline checks without hardware libraries.

**Tech Stack:** Python standard library, urx.URRobot, local GHand Python SDK 3.1.0, unittest.

### Task 1: Specify behavior with offline tests

- [x] Add `tests/test_lite1_pick_place.py` covering translated poses, preservation of orientation, motion/hand ordering and failure interruption using fake hardware at the device boundary.
- [x] Run `python3 -m unittest discover -s tests -p 'test_lite1_pick_place.py' -v`; confirm failure because the new example is absent.

### Task 2: Implement the example and configuration

- [x] Add `config/lite1_pick_place.json` with unset A/TCP, dx=0.1 m, clearance=0.08 m, low initial arm velocity, six active-joint open/close angles, and nonzero position-mode velocity/current limits.
- [x] Add `examples/basic/lite1_pick_place.py`: validate configuration, derive A/B and overhead poses, capture A/TCP without movement, preview offline, execute bounded straight moves and hand commands with status checks, stop and close on failures.
- [x] Require SDK version `3.1.0` before hardware access. Prefer the sibling SDK source or an explicit `--sdk-path`; never import the old project package.
- [x] Run the offline test command again and verify success.

### Task 3: Document and verify

- [x] Add a concise README section with teach, preview, execute, continuous-loop commands; document base axes, rotation-vector units, TCP consistency and hand tuning.
- [x] Run `--help`, dry-run with a temporary taught configuration, and SDK command construction without opening a device.
- [x] Check `git diff --check` and review only task changes; preserve all existing user modifications.

The existing feature checkout is used in place. Hardware motion is left to the operator; no live commands are executed during development.

Validation: 10 offline tests passed; actual SDK 3.1.0 types and POSITION command construction passed with a fake device; --help and offline preview passed. No hardware connected.

Review: confirmed and fixed urx cleanup blocking on link loss. Stop/close attempts are independent and bounded; regression covers a stalled arm stop.
