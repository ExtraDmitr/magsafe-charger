"""Which joint moves when torque comes on? Records every joint + gripper during ONE enable.

RUA aborts an enable ("Moved during enable") if any driven joint, gripper included, moves
more than 0.05 rad in the 0.25 s after torque-on (server-core/src/control_loop/power.rs).
Its report only lists the 5 arm joints, so this samples the station state as fast as it
answers while the enable runs and prints the biggest deviation per joint.

    uv run python scripts/diagnose_enable.py            # arm resting, hands OFF, someone watching
    uv run python scripts/diagnose_enable.py --keep      # if it arms, stay armed (else disarm)

Torque comes ON for a moment: support / watch the arm.
"""
from __future__ import annotations

import argparse
import asyncio
import math
import time

from hebbian_rua.client.station_client import StationClient

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


async def main(keep: bool):
    async with StationClient() as st:
        arm = st.arm(await st.resolve_arm_name(None))
        s0 = await arm.state()
        if s0.mode.value != "disabled":
            print(f"arm is {s0.mode.value}: disarm it first")
            return
        samples = []                                    # (t, joints5, gripper, efforts, mode)
        done = asyncio.Event()

        async def sampler():
            while not done.is_set():
                s = await arm.state()
                samples.append((time.monotonic(), list(s.measured_joints), s.gripper_opening,
                                list(s.measured_joint_efforts or []), s.mode.value))

        task = asyncio.create_task(sampler())
        await asyncio.sleep(0.3)                         # baseline before torque-on
        t_on = time.monotonic()
        print("enabling (torque ON) ...")
        r = await arm.enable(expected_revision=s0.revision)
        await asyncio.sleep(0.3)
        done.set()
        await task
        print(f"result: {r.outcome} {r.detail or ''}   ({len(samples)} samples, "
              f"~{len(samples) / max(1e-6, samples[-1][0] - samples[0][0]):.0f} Hz)")

        base = [x for x in samples if x[0] < t_on] or samples[:1]
        j0, g0 = base[-1][1], base[-1][2]
        after = [x for x in samples if x[0] >= t_on]
        print(f"\n{'joint':14} {'before':>8} {'max dev':>8} {'at +ms':>7}   (RUA limit 0.050 rad)")
        for i, n in enumerate(NAMES):
            devs = [((x[2] - g0) if i == 5 else (x[1][i] - j0[i]), x[0]) for x in after
                    if (x[2] is not None and g0 is not None) or i < 5]
            if not devs:
                print(f"{n:14} {'-':>8}")
                continue
            d, t = max(devs, key=lambda v: abs(v[0]))
            before = g0 if i == 5 else j0[i]
            unit = "(0..1 open)" if i == 5 else f"{math.degrees(d):+.1f} deg"
            flag = "  <-- over" if i < 5 and abs(d) > 0.05 else ""
            print(f"{n:14} {before:+8.3f} {d:+8.3f} {1000 * (t - t_on):7.0f}   {unit}{flag}")
        effs = [max(abs(e) for e in x[3]) for x in after if x[3]]
        if effs:
            print(f"\npeak |effort| after torque-on: {max(effs):.1f} (% rated load)")
        s = await arm.state()
        if s.mode.value in ("holding", "moving") and not keep:
            await arm.disable(expected_revision=s.revision)
            print("disarmed again (torque off). Use --keep to stay armed.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--keep", action="store_true", help="stay armed if the enable succeeds")
    asyncio.run(main(ap.parse_args().keep))
