"""Inspect available script-related API functions."""

import sim
from sim.zmqremoteapi import ZMQRemoteAPI

client = ZMQRemoteAPI(host='127.0.0.1', port=24020)
sim.Object._callMethod = client.call

print("[API-INSPECT] Searching for script-related functions...")
all_attrs = dir(sim)
script_related = [a for a in all_attrs if 'script' in a.lower() or 'lua' in a.lower()]
print(f"Found {len(script_related)} script-related attributes:")
for attr in sorted(script_related):
    print(f"  {attr}")

print("\n[API-INSPECT] Checking script type constants...")
for attr in all_attrs:
    if 'scripttype' in attr.lower():
        try:
            val = getattr(sim, attr)
            print(f"  sim.{attr} = {val}")
        except:
            print(f"  sim.{attr} (not readable)")

print("\n[API-INSPECT] Complete")
