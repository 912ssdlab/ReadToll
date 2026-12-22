"""Run one processed block trace with the ReadToll configuration."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEVICE = HERE / "configs" / "readtoll.xml"
WEIGHTS = ROOT / "modeling data" / "layer_weights.csv"


def inputs():
    device = ET.parse(DEVICE).find("Device_Parameter_Set")
    wear = DEVICE.parent / device.findtext("READTOLL_Initial_Block_PE_File")
    with WEIGHTS.open(encoding="utf-8-sig", newline="") as src:
        weights = list(csv.DictReader(src))
    if sorted(int(r["layer"]) for r in weights) != list(range(258)):
        raise ValueError("Expected 258 NAND layers")
    if any(len(r) != 9 or any(not (0 < float(x) < float("inf"))
                               for k, x in r.items() if k != "layer") for r in weights):
        raise ValueError("Each layer needs eight positive weights")
    blocks = 1
    for tag in ("Flash_Channel_Count", "Chip_No_Per_Channel", "Die_No_Per_Chip",
                "Plane_No_Per_Die", "Block_No_Per_Plane"):
        blocks *= int(device.findtext(".//" + tag))
    with wear.open(encoding="utf-8-sig") as src:
        for _ in range(blocks):
            if not next(src, "").strip().isdigit():
                raise ValueError("Incomplete or invalid P/E count profile")
    with (ROOT / "benchmarks" / "traces.csv").open(encoding="utf-8-sig", newline="") as src:
        manifest = list(csv.DictReader(src))
    with (ROOT / "benchmarks" / "workloads.csv").open(encoding="utf-8-sig", newline="") as src:
        stats = list(csv.DictReader(src))
    if [(x["workload"], x["trace"]) for x in manifest] != [(x["workload"], x["trace"]) for x in stats]:
        raise ValueError("Trace names differ between the two benchmark tables")
    print(f"Validated {len(weights)} layers, {blocks} block P/E counts and {len(manifest)} trace records.")
    return device, manifest


def workload(trace, device):
    xml = ET.Element("MQSim_IO_Scenarios")
    scenario = ET.SubElement(xml, "IO_Scenario")
    flow = ET.SubElement(scenario, "IO_Flow_Parameter_Set_Trace_Based")
    params = dict(Priority_Class="HIGH", Device_Level_Data_Caching_Mode="TURNED_OFF",
                  Initial_Occupancy_Percentage=80, File_Path=str(trace),
                  Percentage_To_Be_Executed=100, Relay_Count=5, Time_Unit="NANOSECOND")
    for name, tag in [("Channel_IDs","Flash_Channel_Count"), ("Chip_IDs","Chip_No_Per_Channel"),
                      ("Die_IDs","Die_No_Per_Chip"), ("Plane_IDs","Plane_No_Per_Die")]:
        params[name] = ",".join(map(str, range(int(device.findtext(".//" + tag)))))
    for name, value in params.items():
        ET.SubElement(flow, name).text = str(value)
    return ET.ElementTree(xml)


def fingerprint(trace):
    digest = hashlib.sha256()
    with trace.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def replay(trace, output, device, manifest, addressing):
    exe = HERE / ("MQSim.exe" if os.name == "nt" else "MQSim")
    if not exe.is_file():
        raise FileNotFoundError("Build the simulator first with make -C mqsim")
    digest = fingerprint(trace)
    match = next((x for x in manifest if x["sha256"] == digest), None)
    if not match:
        print("Input differs from the eight evaluation traces. Results will be specific to this input.")
    mode = addressing or (match["prefill_addressing"] if match else "legacy")
    output.mkdir(parents=True, exist_ok=False)
    xml = output / "workload.xml"
    workload(trace, device).write(xml, encoding="utf-8")
    env = {k:v for k,v in os.environ.items() if not k.startswith(("MQSIM_", "READTOLL_"))}
    env.update(READTOLL_PREFILL_LAYOUT="randomized", READTOLL_PREFILL_SEED="20261213",
               READTOLL_PREFILL_REPLAY_ADDRESSING=str(int(mode == "nvme_replay")),
               READTOLL_LAYER_WEIGHTS=str(WEIGHTS))
    cmd = [str(exe), "-i", str(DEVICE), "-w", str(xml)]

    def run(name, **options):
        path = output / name
        with path.open("w", encoding="utf-8") as log:
            subprocess.run(cmd, cwd=output, env=dict(env, **options), stdin=subprocess.DEVNULL,
                           stdout=log, stderr=subprocess.STDOUT, check=True)
        return path

    # Check the initial mapping in a separate process before issuing host I/Os.
    audit = run("mapping.log", READTOLL_INITIAL_MAPPING_AUDIT="1")
    result = re.search(r"READTOLL_RO_INITIAL,([a-fA-F0-9]{16})", audit.read_text(errors="replace"))
    if result is None:
        raise RuntimeError("Initial mapping audit failed. See mapping.log")
    log = run("replay.log", READTOLL_INITIAL_READONLY="1", READTOLL_READONLY_PHASED="1",
              READTOLL_FIRST_ROUND_WRITES="1", READTOLL_LDPC_HISTOGRAM="1",
              READTOLL_EXPECT_INITIAL_FINGERPRINT=result.group(1))
    final = None
    policy = None
    with log.open(errors="replace") as src:
        for line in src:
            if "READTOLL_STRICT_NS," in line:
                final = [int(n) for n in line.partition("READTOLL_STRICT_NS,")[2].strip().split(",")]
            if "READTOLL_POLICY " in line:
                policy = dict(re.findall(r"(\w+)=(\d+)", line.partition("READTOLL_POLICY ")[2]))
    if final is None or len(final) != 12 or policy is None:
        raise RuntimeError("Missing end-of-replay counters. See replay.log")
    n, total = final[-2:]
    slow, tail = final[4:6]
    if n != sum(final[:2]) or slow != (n + 99)//100 or not n:
        raise RuntimeError("Unexpected device sample counts")
    stats = dict(trace=trace.name, sha256=digest, prefill_addressing=mode,
                 workload=match["workload"] if match else None, io_count=n,
                 mean_ms=total/n/1e6, slowest_1pct_mean_ms=tail/slow/1e6,
                 queue_admissions=int(policy["admissions"]), peak_hash_array_bytes=int(policy["peak_compact_bytes"]))
    (output/"readtoll.json").write_text(json.dumps(stats, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(stats, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Validate bundled inputs without running MQSim")
    parser.add_argument("--trace", type=Path, help="Processed MQSim block trace")
    parser.add_argument("--output", type=Path, help="New output directory for this run")
    parser.add_argument("--prefill-addressing", choices=["legacy", "nvme_replay"], help="Override trace-specific addressing")
    args = parser.parse_args()
    device, manifest = inputs()
    if args.check:
        return
    if not args.trace or not args.output:
        parser.error("Supply --trace and --output, or use --check")
    replay(args.trace.resolve(strict=True), args.output.resolve(), device, manifest, args.prefill_addressing)


if __name__ == "__main__":
    main()
