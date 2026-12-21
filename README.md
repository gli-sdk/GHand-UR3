# GHand-UR3

**English** | [简体中文](README.zh.md)

GHand-UR3 shows how to coordinate a UR3 arm with a GHand dexterous hand. Use the GHand 5 model to calculate palm poses and explore the reachable workspace. On hardware, grasp a target with GHand 5 or repeatedly lift and return an object to the same spot with GHand Lite1.

[Lite1 guide](#lite1) · [GHand 5 setup and examples](#ghand-5) · [Robot models](URDF/) · [Troubleshooting](#troubleshooting)

## Real-world demo

| Automotive component handling |
| :---: |
| [![UR3 and GHand handling an automotive component](docs/transfer-preview-en.gif)](docs/transfer-en.mp4) |
| [▶ Watch the full video (MP4)](docs/transfer-en.mp4) |

## Choose a starting point

All examples require Python 3.10 or later.

| Task | Requirements | Entry point |
|---|---|---|
| Preview a Lite1 cycle offline | Python only | [Pick-and-place script](examples/basic/lite1_pick_place.py) |
| Analyze the GHand 5 workspace offline | [Local Python package and dependencies](#ghand-5) | [Palm pose](examples/basic/ur3_g5_fk.py) · [Workspace scan](examples/basic/scan_workspace.py) |
| Grasp with GHand 5 | GHand 5 Python environment, UR3, GHand 5 over EtherCAT, CAN-FD, or RS-485 | [Fixed target](examples/extended/fixed_target_grasp.py) · [Adaptive grasp](examples/extended/adaptive_grasp_demo.py) |
| Repeat a cycle with Lite1 | UR3, GHand Lite1 over EtherCAT, Linux, urx, CMake ≥ 3.16, a C++11 compiler, GHand C++ SDK 3.1.0 | [Build the bridge and teach a pose](#lite1) |

## Related repositories

| Project | Purpose | Repository |
|---|---|---|
| GHand C++ SDK | Hand control API used by the Lite1 bridge | [GitHub · V3.1.0](https://github.com/gli-sdk/GHand-Cpp-SDK/tree/V3.1.0) |
| GHand Python SDK | Standalone examples for controlling the hand and reading its state | [GitHub](https://github.com/gli-sdk/GHand-Python-SDK) |

## Quick start

```bash
git clone https://github.com/gli-sdk/ghand_ur3.git
cd ghand_ur3
```

### Preview a pick-and-place cycle offline

Run this command from the repository root. No hardware or SDK is required.

```bash
python examples/basic/lite1_pick_place.py
```

The script prints the grasp pose A, the waypoint directly above it, and the motion sequence. Each cycle grasps the object at A, lifts it vertically, and releases it back at A.

### Lite1

Build GHand C++ SDK 3.1.0 on Linux first. Check that it contains `build/libghand.so.3.1.0` and `config/ghandlite1.json`. Replace the example path below and run from the repository root.

```bash
SDK=/path/to/GHand-Cpp-SDK
python -m pip install urx
cmake -S native/lite1_bridge -B build -DGHAND_SDK_ROOT="$SDK"
cmake --build build -j2
```

#### Configuration

Edit [the Lite1 configuration](config/lite1_pick_place.json) for your setup. The saved values come from a test installation.

- Set `cpp_sdk_dir` to the SDK directory used above, `robot_ip` to the UR3 address and `hand_interface` to the EtherCAT network interface.
- Teaching saves `a_pose` as XYZ in metres and a rotation vector in radians. `clearance_m` sets the lift along base Z. Check `arm_velocity` (m/s) and `arm_acceleration` (m/s²) before motion.
- `open_angles_deg` sets the pre-grasp and release angles. For the five flexion joints, verify the closing direction before setting `grasp_currents_pct` to signed, nonzero integer percentages of current. The thumb AA joint holds position.

#### Read-only checks

```bash
python examples/basic/lite1_pick_place.py --status
python examples/basic/lite1_pick_place.py --arm-status
```

#### Teaching and motion

> **Safety** — The Lite1 startup sequence can change both arm position and orientation. Clear the return and lift paths before execution. The script cannot detect obstacles or confirm a secure grasp. Extended tests encountered link loss, thumb stalls, and joint overheating.

Run `python examples/basic/lite1_pick_place.py` with one option at a time.

1. `--hand-test` moves only the hand. Use `p` to pre-shape, `g` to grasp, `o` to release and `q` to stop and exit.
2. `--teach` moves the hand to the pre-grasp pose and holds it. Use the pendant to position the arm at A. Exit freedrive, stop the pendant program and press Enter to save. Teach again after changing the pre-grasp pose.
3. Run without arguments to preview the new path. Once clear, use `--execute --cycles 1` for one cycle. Startup may raise the arm, align XY and orientation, then descend to A.

Ctrl+C attempts to stop both devices. It does not automatically release the object or return to A. A lost connection can prevent stop commands from reaching the devices.

#### Troubleshooting

- If EtherCAT initialization fails, check the interface name, link and raw socket permissions on `build/lite1_hand_bridge`.
- If `--status` exits before showing joint details, close other SDK connections and query the bridge directly. Replace `eth0` with your interface and use the same `SDK` path as above.

```bash
GHAND_SDK_CONFIG="$SDK/config" ./build/lite1_hand_bridge --device eth0 <<'EOF'
{"action":"status"}
{"action":"quit"}
EOF
```

Joint error 12 means motor overheating. Save the feedback and investigate before restarting. The script does not clear faults automatically.

### GHand 5

Install the matching [collision_sdk wheel](wheels/) from the repository root. The example uses Linux x86_64 with CPython 3.12. For Windows x64 with CPython 3.13, substitute the `cp313` wheel. Verify the palm pose offline before connecting hardware.

```bash
python -m pip install wheels/collision_sdk-0.1.0-cp312-cp312-linux_x86_64.whl
python -m pip install -r requirements.txt
python -m pip install -e .
python examples/basic/ur3_g5_fk.py
```

## Repository and documentation

- [examples/](examples/) contains [basic controls](examples/basic/) and [advanced grasping examples](examples/extended/).
- [config/](config/) stores Lite1 settings. See the [configuration reference](#configuration) for fields and units.
- [native/lite1_bridge/](native/lite1_bridge/) contains the Lite1 C++ bridge.
- [src/ur3_ghand/](src/ur3_ghand/) contains the Python modules for UR3 and GHand 5.
- [docs/](docs/) contains the demo GIF and video.

## Contributing

Use [GitHub Issues](https://github.com/gli-sdk/ghand_ur3/issues) for bug reports and feature requests. Pull requests are welcome. Include your hand model, operating system, SDK version, reproduction commands, and error logs when reporting a bug.

## Contact

For product inquiries and partnerships, email [info@glitech.com](mailto:info@glitech.com).

## Credits and license

The Lite1 example uses `urx` to control the UR3 and the GHand C++ SDK to control the hand.

The Python package in this repository uses the [MIT License](https://opensource.org/license/mit). Third-party SDKs and dependencies retain their respective licenses.
