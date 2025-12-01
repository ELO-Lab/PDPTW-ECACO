# A memetic ant colony optimization algorithm for the large-scale pickup and delivery problem with time windows
[![MIT licensed](https://img.shields.io/badge/license-MIT-brightgreen.svg)](LICENSE.md)

Thai Khac Nguyen, Nam Hoai Nguyen, Ngoc Hoang Luong

## Setup
- Clone this repo:
```
$ git clone https://github.com/ELO-Lab/PDPTW-ECACO
$ cd PDPTW-ECACO
```

- Download Li & Lim benchmark in [here](https://www.sintef.no/projectweb/top/pdptw/li-lim-benchmark/)

## Usage
### Run single instance
```shell
bash ./scripts/run_single.sh \
    --seed <value> \
    --input <path instance> \
    --size <number> \
    --output <path output folder> \
    --algorithm <algorithm name>
```
#### Parameters
- `-s`, `--seed <value>`
Random seed for reproducibility.

- `-i`, `--input <path instance>`
Path to the input instance file.

- `-z`, `--size <number>`
Size parameter used by the algorithm. Valid values: **100, 200, 400, 600, 800, 1000**

- `-o`, `--output <path output folder>`
Output folder where results will be stored.

- `-a`, `--algorithm <algorithm name>`
Algorithm to use (`BP`, `OP`, `ACO_BP`, `ACO_OP`, `ECACO_BP`, `ECACO_OP`, `MS_ALNS`, `AHNS`).

#### Example
```
bash ./scripts/run_single.sh \
  --seed 20521888 \
  --input ./dataset/lim-lim/lr101.txt \
  --size 100 \
  --output ./outputs/OP/lr101 \
  --algorithm OP
```


## Acknowledgement
Our source code is inspired by [math-pdptw](https://github.com/cssartori/math-pdptw)
