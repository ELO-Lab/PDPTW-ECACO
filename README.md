# A memetic ant colony optimization algorithm for the large-scale pickup and delivery problem with time windows
[![MIT licensed](https://img.shields.io/badge/license-MIT-brightgreen.svg)](LICENSE.md)

Thai Khac Nguyen, Nam Hoai Nguyen, Ngoc Hoang Luong

## Setup
- Clone this repo:
```
$ git clone https://github.com/thainguyen20602/PDPTW-ECACO.git
$ cd PDPTW-ECACO
```

- Install GCC-7 and G++-7 compiler

```
sudo add-apt-repository ppa:ubuntu-toolchain-r/test
sudo apt update
sudo apt install gcc-7 g++-7

# Set gcc-7 and g++-7 as default
sudo update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-7 70
sudo update-alternatives --install /usr/bin/g++ g++ /usr/bin/g++-7 70

```

-  Install Boost library
```
sudo apt update
sudo apt install libboost-all-dev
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
