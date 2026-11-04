"""Legacy G5 adaptive grasp example; execution controls real hardware using the
retained Python package. This is separate from the Lite1 fixed-point C++ workflow.
"""
import logging
from pathlib import Path
import sys
import time
from typing import Optional

from ur3_ghand.hand import CommunicationError, HandStateError, ProductType, configure_logging
from ur3_ghand.hand.ghand import CommType, GHand

# _logger = logging.getLogger(__name__)
# configure_logging(level=logging.INFO)
ROOT = Path(__file__).resolve().parents[2] 
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from ur3_ghand.adaptive_grasp import (
    AdaptiveGrasper,
)
from ur3_ghand.adaptive_grasp.demo_config import build_demo_runtime_config

def main() -> None:
    # logging.basicConfig(level=logging.INFO)

    hand = GHand(product_type=ProductType.G5, comm_type=CommType.ETHERCAT)
    grasper: Optional[AdaptiveGrasper] = None

    connected = hand.open("auto")
    runtime_config = build_demo_runtime_config()
    try:
        if not connected:
            print("Connection failed.")
            return

        if not hand.tactile_open():
            print("Failed to open tactile sensors.")
            return
        time.sleep(0.5)

        config = runtime_config.adaptive_config
        grasper = AdaptiveGrasper(hand=hand, config=config)

        print("Starting adaptive grasp...")
        print(
            f"release_hold_time_s={config.release_hold_time_s}, "
            f"default_object={config.default_object}"
        )

        grasp_ok = grasper.grasp_core()
        if not grasp_ok:
            print(f"Grasp failed at the state={grasper.get_state().value}")
            return

        print("Holding object...")
        final_state = grasper.wait_for_completion()
        print(f"Final state: {final_state.value}")
        print("Grasp Done.")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
        if grasper is not None:
            print("Sending quick release command...")
            grasper.emergency_release(wait_s=runtime_config.interrupt_release_wait_s)
    except CommunicationError as exc:
        print(f"\n[Communication Error] {exc}")
    except HandStateError as exc:
        print(f"\n[Hand State Error] {exc}")
    except Exception as exc:
        print(f"\n[Unexpected Error] {type(exc).__name__}: {exc}")
    finally:
        hand.tactile_close()
        hand.close()
        time.sleep(0.2)  # wait for hardware teardown


if __name__ == "__main__":
    main()
