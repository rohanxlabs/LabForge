"""Minimal connection and synchronized-stepping check for CoppeliaSim API v2.

Start CoppeliaSim with a blank scene and its ZeroMQ Remote API v2 service
enabled, then run this module from the project virtual environment.
"""

import os
import sys
import traceback
from pathlib import Path

from dotenv import load_dotenv

ROOT = Path(__file__).resolve().parents[1]

try:
    import sim
    from sim.zmqremoteapi import ZMQRemoteAPI
except ImportError as exc:
    raise SystemExit(
        "CoppeliaSim Remote API v2 client is unavailable. Activate the project "
        "environment and install the documented coppeliasim-python package. "
        f"Details: {exc}"
    ) from exc


def main() -> int:
    load_dotenv(ROOT / ".env")
    host = os.getenv("COPPELIASIM_HOST", "127.0.0.1").strip() or "127.0.0.1"
    port_value = os.getenv("COPPELIASIM_PORT", "24020").strip() or "24020"
    try:
        broker_port = int(port_value)
        if not 1 <= broker_port <= 65535:
            raise ValueError
    except ValueError:
        print(
            f"Invalid COPPELIASIM_PORT value {port_value!r}; expected a port from 1 to 65535.",
            file=sys.stderr,
        )
        return 2

    remote_api = None
    connection_established = False
    simulation_started = False
    exit_code = 0
    steps_completed = 0
    try:
        remote_api = ZMQRemoteAPI(host=host, broker_port=broker_port)
        sim.Object._callMethod = remote_api.call
        connection_established = True
        print(f"Connected to CoppeliaSim Remote API v2 at {host}:{broker_port}.")

        sim.self.setStepping(True)
        sim.scene.simulation.start()
        simulation_started = True
        print("Simulation started in synchronized stepping mode (sysCall_thread).")

        done = False
        thread_error = None

        def s_thread():
            nonlocal done, steps_completed, thread_error
            try:
                while int(sim.scene.simulation.state) == 0:
                    sim.self.step()
                for _ in range(10):
                    sim.self.step()
                    steps_completed += 1
                    print(
                        f"Completed synchronized step {steps_completed}/10; "
                        f"simulation time: {sim.scene.simulation.time:.3f} s"
                    )
            except BaseException as exc:
                thread_error = exc
            finally:
                done = True

        # Register sysCall_thread last so ZMQRemoteAPI-2-worker runs the loop
        # synchronously without yielding between remote API calls.
        remote_api.registerCallback("sysCall_thread", s_thread, True)
        while not done:
            remote_api.spinSome(1.0)
        if thread_error is not None:
            raise thread_error
    except KeyboardInterrupt:
        print("Interrupted; stopping simulation.", file=sys.stderr)
        exit_code = 130
    except Exception as exc:
        if connection_established:
            print(f"Simulation control failed: {exc}", file=sys.stderr)
        else:
            print(
                f"Could not connect to the CoppeliaSim Remote API v2 broker at "
                f"{host}:{broker_port}: {exc}",
                file=sys.stderr,
            )
            print(
                "Start CoppeliaSim and enable its 'ZMQ remote API v2' add-on. "
                "The default v2 broker port is 24020; set COPPELIASIM_HOST and "
                "COPPELIASIM_PORT in .env if you changed it.",
                file=sys.stderr,
            )
        traceback.print_exc(file=sys.stderr)
        exit_code = 1
    finally:
        if simulation_started:
            try:
                sim.scene.simulation.stop()
                print("Simulation stopped.")
            except Exception as exc:
                print(f"Could not stop simulation cleanly: {exc}", file=sys.stderr)
                traceback.print_exc(file=sys.stderr)
                exit_code = 1
        if remote_api is not None:
            try:
                remote_api.cleanup()
                print("Remote API connection closed.")
            except Exception as exc:
                print(f"Could not close the Remote API connection cleanly: {exc}", file=sys.stderr)
                traceback.print_exc(file=sys.stderr)
                exit_code = 1

    print(f"Simulation steps completed: {steps_completed}/10.")
    if exit_code == 0 and steps_completed == 10:
        print("Smoke test completed successfully.")
    elif exit_code == 0:
        print("Smoke test did not complete any simulation steps.", file=sys.stderr)
        exit_code = 1

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
