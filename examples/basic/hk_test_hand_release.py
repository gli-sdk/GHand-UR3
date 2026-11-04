"""Legacy G5 / UR3 example. Uses the retained Python package, not the Lite1 C++ bridge.
See docs/legacy-g5.md for dependencies and hardware requirements.

Simple GHand release smoke test.

Run this file only when the G5 hand is connected over EtherCAT.
"""

from __future__ import annotations

import logging
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.adaptive_grasp import AdaptiveGrasper
from ur3_ghand.adaptive_grasp.demo_config import build_demo_runtime_config
from ur3_ghand.hand import ProductType, configure_logging
from ur3_ghand.hand.ghand import CommType, GHand

LOGGER = logging.getLogger(__name__)
GRASP_HOLD_TIME_S = 10.0


def main() -> None:
    logging.basicConfig(level=logging.INFO)
    configure_logging(level=logging.INFO)

    hand = GHand(product_type=ProductType.G5, comm_type=CommType.ETHERCAT)
    grasper: AdaptiveGrasper | None = None
    runtime_config = build_demo_runtime_config(hold_time_s=GRASP_HOLD_TIME_S)

    try:
        if not hand.open("auto"):
            print("Hand connection failed.")
            return
        if not hand.tactile_open():
            print("Failed to open tactile sensors.")
            return

        grasper = AdaptiveGrasper(hand=hand, config=runtime_config.adaptive_config)
        print("Sending release/open command...")
        grasper.release()
        time.sleep(1)
        print("GHand release smoke test done.")
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
        if grasper is not None:
            grasper.emergency_release(wait_s=runtime_config.interrupt_release_wait_s)
    finally:
        hand.tactile_close()
        hand.close()


if __name__ == "__main__":
    main()
