# PIAR: Path-Improved Adaptive Routing for Dragonfly Networks

[English](README.md) | [简体中文](README_CN.md)

This repository contains the source code for **PIAR**, a path-improved adaptive routing algorithm for Dragonfly networks, published at **IEEE CLUSTER 2025**. The implementation is based on the BookSim 2.0 cycle-accurate interconnection network simulator.

## Overview

Dragonfly is a promising interconnection topology for next-generation exascale systems because of its scalability, low diameter, and cost efficiency. Adaptive routing is important for fully exploiting its performance potential.

Traditional **UGAL** routing uses Valiant routing to construct non-minimal paths. However, it may introduce unnecessary hops and increase the average path length, network latency, and traffic load. In addition, routing decisions based mainly on local congestion information may not accurately reflect congestion along an entire path.

**PIAR (Path-Improved Adaptive Routing)** considers both local and global channel status when selecting a path and prioritizes non-minimal paths with fewer hops. The design reduces unnecessary detours and improves overall network performance.

## Features

- PIAR adaptive routing for Dragonfly networks
- Path selection based on local and global channel conditions
- Preference for lower-hop non-minimal paths
- Configuration files for comparing minimal routing and PIAR
- BookSim-based cycle-accurate simulation

## Repository Structure

```text
.
├── doc/        # BookSim documentation
├── runfiles/   # Additional experiment configurations and scripts
├── src/        # BookSim and PIAR source code
│   └── configs/
│       ├── dragonflynew_uniform_min.conf
│       └── dragonflynew_uniform_piar.conf
├── utils/      # Utility scripts
├── README.md
├── README_CN.md
└── LICENSE.md
```

## Building BookSim

### Prerequisites

The build requires a C/C++ toolchain, GNU Make, Flex, and Bison. On Ubuntu or Debian, install them with:

```bash
sudo apt update
sudo apt install build-essential flex bison
```

Flex generates the lexical analyzer for BookSim's configuration parser, while Bison generates its syntax parser.

### Clone and compile

```bash
git clone https://github.com/zhwang1224/PIAR_CLUSTER-2025.git
cd PIAR_CLUSTER-2025/src
make
```

The build is successful when the `booksim` executable appears in `src/`. You can verify it with:

```bash
test -x booksim && echo "BookSim was built successfully."
```

To perform a clean rebuild:

```bash
make clean
make
```

## Running the Examples

Run the following commands from the `src` directory.

Minimal routing baseline:

```bash
./booksim configs/dragonflynew_uniform_min.conf
```

PIAR routing:

```bash
./booksim configs/dragonflynew_uniform_piar.conf
```

The baseline configuration uses `routing_function = min` and two virtual channels. The PIAR configuration uses `routing_function = PIAR` and four virtual channels. Other parameters, including topology size, traffic pattern, link latency, and injection rate, can be edited in the corresponding `.conf` file.

BookSim also accepts parameter overrides on the command line. For example:

```bash
./booksim configs/dragonflynew_uniform_piar.conf injection_rate=0.05
```

If you run BookSim from the repository root instead, use:

```bash
./src/booksim src/configs/dragonflynew_uniform_piar.conf
```

## Troubleshooting

- `flex: No such file or directory`: install the `flex` package.
- `bison: No such file or directory`: install the `bison` package.
- `g++: No such file or directory`: install `build-essential` (or an equivalent C/C++ toolchain for your distribution).
- Errors after changing source files: run `make clean` and then `make` again.

## Citation

If you find this code useful in your research, please cite our paper:

```bibtex
@inproceedings{wang2025piar,
  title        = {PIAR: Path-Improved Adaptive Routing for Dragonfly Networks},
  author       = {Wang, Zhenghao and Wang, Qiang and Lai, Mingche and Xu, Jiaqing and Xu, Jinbo and Xie, Min and Chen, Guo},
  booktitle    = {2025 IEEE International Conference on Cluster Computing (CLUSTER)},
  pages        = {1--11},
  year         = {2025},
  organization = {IEEE}
}
```

## About BookSim

[BookSim](https://github.com/booksim/booksim2) is a cycle-accurate interconnection network simulator originally developed for *Principles and Practices of Interconnection Networks*. BookSim 2.0 supports a range of topologies and routing algorithms and provides options for customizing router microarchitecture.

If BookSim contributes to your research, please also cite:

> Nan Jiang, Daniel U. Becker, George Michelogiannakis, James Balfour, Brian Towles, John Kim, and William J. Dally. “A Detailed and Flexible Cycle-Accurate Network-on-Chip Simulator.” In *Proceedings of the 2013 IEEE International Symposium on Performance Analysis of Systems and Software*, 2013.

## License

See [LICENSE.md](LICENSE.md) for license information.
