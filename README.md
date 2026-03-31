# PIAR: Path-Improved Adaptive Routing for Dragonfly Networks

This repository contains the source code for **PIAR**, a path-improved adaptive routing algorithm for Dragonfly networks, published at **IEEE CLUSTER 2025**.

## Overview

Dragonfly topology is widely regarded as a promising interconnection network for next-generation exascale supercomputing systems due to its strong scalability, low latency, and cost efficiency. Adaptive routing is critical to fully exploiting the performance potential of Dragonfly networks.

Traditional **UGAL** routing uses the Valiant mechanism to select non-minimal paths. However, it often does not sufficiently consider the additional hop count introduced by non-minimal routing, which may unnecessarily increase average path length, network latency, and traffic load. In addition, UGAL estimates congestion along the routing path mainly from local information, which can lead to inaccurate routing decisions and limited performance.

To address these issues, this repository implements **PIAR (Path-Improved Adaptive Routing)**, a novel adaptive routing algorithm for Dragonfly networks. PIAR dynamically selects paths according to both local and global channel status, while prioritizing non-minimal paths with fewer hops. This design helps reduce latency and traffic load, thereby improving overall network performance. The repository also includes the implementation corresponding to the routing computation microarchitecture described in the paper.

## Features

- Implementation of the **PIAR** adaptive routing algorithm
- Support for **Dragonfly** network routing experiments
- Path selection that considers both **local** and **global** channel conditions
- Preference for lower-hop non-minimal paths to reduce unnecessary detours
- Codebase for reproducing the routing behavior discussed in the paper

## Repository Structure

A typical repository layout is as follows:

```text
.
├── doc/        # Documents, notes, or supplementary material
├── runfiles/   # Configuration files and scripts for running experiments
├── src/        # Main source code
├── utils/      # Utility scripts and helper functions
├── README.md
├── LICENSE.md
└── .gitignore
```

If you find this code useful in your research, please cite our paper:

```
@inproceedings{wang2025piar,
  title={PIAR: Path-Improved Adaptive Routing for Dragonfly Networks},
  author={Wang, Zhenghao and Wang, Qiang and Lai, Mingche and Xu, Jiaqing and Xu, Jinbo and Xie, Min and Chen, Guo},
  booktitle={2025 IEEE International Conference on Cluster Computing (CLUSTER)},
  pages={1--11},
  year={2025},
  organization={IEEE}
}
```


BookSim Interconnection Network Simulator
=========================================

BookSim is a cycle-accurate interconnection network simulator.
Originally developed for and introduced with the [Principles and Practices of Interconnection Networks](http://cva.stanford.edu/books/ppin/) book, its functionality has since been continuously extended.
The current major release, BookSim 2.0, supports a wide range of topologies such as mesh, torus and flattened butterfly networks, provides diverse routing algorithms and includes numerous options for customizing the network's router microarchitecture.

---

If you use BookSim in your research, we would appreciate the following citation in any publications to which it has contributed:

Nan Jiang, Daniel U. Becker, George Michelogiannakis, James Balfour, Brian Towles, John Kim and William J. Dally. A Detailed and Flexible Cycle-Accurate Network-on-Chip Simulator. In *Proceedings of the 2013 IEEE International Symposium on Performance Analysis of Systems and Software*, 2013.

---
