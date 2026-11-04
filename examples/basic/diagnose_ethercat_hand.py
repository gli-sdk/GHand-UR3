"""Legacy Python EtherCAT adapter probe for the G5 path.
For Lite1 joint faults use the C++ bridge or SDK 09_hand_state; see docs/lite1-troubleshooting.md.

Diagnose EtherCAT hand connection by testing each network interface.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.hand.comm.ethercat_client import EthercatClient


def main() -> None:
    client = EthercatClient()
    adapters = client.search()
    print(f"Found {len(adapters)} network interface(s): {adapters}")

    for adapter in adapters:
        print(f"\nTesting adapter: {adapter}")
        test_client = EthercatClient()
        try:
            if test_client.connect(adapter):
                print(f"  -> SUCCESS: EtherCAT slave found on {adapter}")
                test_client.disconnect()
            else:
                print(f"  -> No EtherCAT slave on {adapter}")
        except Exception as exc:
            print(f"  -> Error on {adapter}: {exc}")


if __name__ == "__main__":
    main()
