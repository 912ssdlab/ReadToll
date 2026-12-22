# ReadToll

*Refresh Scheduling for 3D NAND SSDs Considering Layer Variation and Decoding Cost*

A NAND page can require extra LDPC decoding long before its retention deadline. ReadToll migrates frequently read pages early to avoid repeated decoding delays.

ReadToll groups foreground page reads into [windows of 8,192 reads](mqsim/src/ssd/ReadHistory.h). A page is hot if it appears in each of the last three windows without an intervening overwrite. The [scheduler](mqsim/src/ssd/MigrationPolicy.cpp) considers hot pages in Q3 and Q4, the two quartiles with the highest predicted raw bit error rates. It selects those that need extra decoding now or are likely to need it by the next window boundary.

Migrations normally run during idle periods. A migration becomes urgent when the extra decoding time per read or the total since queue admission reaches **242 µs**, the difference in cumulative read latency between LDPC levels 3 and 1 (327 µs − 85 µs).

## Results

Across eight equally weighted workloads, ReadToll reduced mean I/O latency by **34.61%** and tail latency by **28.61%** relative to Deadline. We define tail latency as the mean response time of the slowest 1% of device I/Os across all five passes.

[results.xlsx](results.xlsx) includes comparisons with Baseline, Deadline, and LDR. The [simulator](mqsim/) runs ReadToll only.

| Worksheet | Data | Paper |
| --- | --- | --- |
| `latency` | Mean and tail latency by workload and policy (Baseline = 1 for normalized values) | Figures 4 and 5 |
| `media` | Page migrations, NAND reads, block refreshes, and LDPC levels | Figure 6 and Section IV-B |
| `motivation` | Weak-layer reads, service time, and extra decoding time in the first Baseline pass | Figures 1 and 2 |
| `overhead` | Queue admissions, lookup time, and hash table storage | Figure 7 |
| `summary` | Average latency reductions across workloads | Section IV-B |
| `workloads` | Request counts, sizes, and interarrival times | Table 2 |

In Table 2, **Hot R** is the percentage of unique pages read in one pass that were read at least three times.

## Build and replay

On Linux, use GNU Make, a C++11 compiler, and Python 3.8 or later. From the repository root, check the [layer weights](modeling%20data/layer_weights.csv), [initial block P/E counts](modeling%20data/prxy_0_94x_block_pe.csv), and [benchmark tables](benchmarks/), then build MQSim.

```sh
python3 mqsim/run_readtoll.py --check
make -C mqsim -j4
```

Supply a processed trace and a new output directory. The repository includes [trace names and SHA-256 checksums](benchmarks/traces.csv) but no I/O traces.

```sh
python3 mqsim/run_readtoll.py --trace /path/to/505_0_24.csv --output runs/ali_505
```

Omit the header and separate fields with spaces. Each line lists the arrival time (ns), device ID, starting sector, sector count, and operation (`0` for write, `1` for read), in that order.

The [script](mqsim/run_readtoll.py) uses the [ReadToll configuration](mqsim/configs/readtoll.xml) and replays all requests once, then replays only reads four more times while preserving the SSD state. It writes the run summary to `readtoll.json` in the output directory.

## Acknowledgments

ReadToll is based on [MQSim](https://github.com/CMU-SAFARI/MQSim) by [Tavakkol et al. (FAST 2018)](https://www.usenix.org/conference/fast18/presentation/tavakkol). The source includes the [MQSim](mqsim/LICENSE) and [RapidXML](mqsim/src/utils/rapidxml/license.txt) licenses.
