# GHand-UR3

**English** | [简体中文](README.zh.md)

GHand-UR3 shows how to coordinate a UR3 arm with a GHand dexterous hand. Use the GHand 5 model to calculate palm poses and explore the reachable workspace. On hardware, grasp a target with GHand 5 or repeatedly lift and return an object to the same spot with GHand Lite1.

[Lite1 guide](docs/lite1-usage.md) · [GHand 5 setup and examples](docs/legacy-g5.md) · [Robot models](URDF/) · [Troubleshooting](docs/lite1-troubleshooting.md)

## Real-world demo

| Automotive component handling |
| :---: |
| [![UR3 and GHand handling an automotive component](docs/transfer-preview-en.gif)](docs/transfer-en.mp4) |
| [▶ Watch the full video (MP4)](docs/transfer-en.mp4) |

## Choose a starting point

All examples require Python 3.10 or later. The linked guides are in Chinese.

| Task | Requirements | Entry point |
|---|---|---|
| Preview a Lite1 cycle offline | Python only | [Pick-and-place script](examples/basic/lite1_pick_place.py) |
| Analyze the GHand 5 workspace offline | [Local Python package and dependencies](docs/legacy-g5.md) | [Palm pose](examples/basic/ur3_g5_fk.py) · [Workspace scan](examples/basic/scan_workspace.py) |
| Grasp with GHand 5 | GHand 5 Python environment, UR3, GHand 5 over EtherCAT, CAN-FD, or RS-485 | [Fixed target](examples/extended/fixed_target_grasp.py) · [Adaptive grasp](examples/extended/adaptive_grasp_demo.py) |
| Repeat a cycle with Lite1 | UR3, GHand Lite1 over EtherCAT, Linux, urx, CMake ≥ 3.16, a C++11 compiler, GHand C++ SDK 3.1.0 | [Build the bridge and teach a pose](docs/lite1-usage.md) |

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

### Run on hardware

**GHand Lite1** — Follow the [setup guide](docs/lite1-usage.md) to build the bridge and review the [configuration](config/lite1_pick_place.json). Use `--status` and `--arm-status` to check the hand and arm separately. Test the hand pose, teach A on your setup, and preview the path again.

> **Safety** — The Lite1 startup sequence can change both arm position and orientation. Clear the return and lift paths before execution. The script cannot detect obstacles or confirm a secure grasp. Extended tests encountered link loss, thumb stalls, and joint overheating. See the [test records](docs/lite1-project-status.md).

**GHand 5** — Follow the [installation guide](docs/legacy-g5.md) to install the local Python package. Run the offline forward kinematics example before connecting the hardware for grasping. The bundled [collision_sdk wheels](wheels/) support only Linux x86_64 with CPython 3.12 and Windows x64 with CPython 3.13.

## Repository and documentation

- [examples/](examples/) contains [basic controls](examples/basic/) and [advanced grasping examples](examples/extended/).
- [config/](config/) stores Lite1 settings. See the [configuration reference](docs/lite1-configuration.md) for fields and units.
- [native/lite1_bridge/](native/lite1_bridge/) contains the Lite1 C++ bridge.
- [src/ur3_ghand/](src/ur3_ghand/) contains the Python modules for UR3 and GHand 5.
- [docs/](docs/README.md) indexes the guides, troubleshooting notes, and test records.

## Contributing

Use [GitHub Issues](https://github.com/gli-sdk/ghand_ur3/issues) for bug reports and feature requests. Pull requests are welcome. Include your hand model, operating system, SDK version, reproduction commands, and error logs when reporting a bug.

## Contact

For product inquiries and partnerships, email [info@glitech.com](mailto:info@glitech.com).

## Credits and license

The Lite1 example uses `urx` to control the UR3 and the GHand C++ SDK to control the hand.

The Python package in this repository uses the [MIT License](https://opensource.org/license/mit). Third-party SDKs and dependencies retain their respective licenses.
