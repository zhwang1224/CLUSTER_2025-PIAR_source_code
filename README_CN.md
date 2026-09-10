# PIAR：面向 Dragonfly 网络的路径改进自适应路由

[English](README.md) | [简体中文](README_CN.md)

本仓库包含 **PIAR（Path-Improved Adaptive Routing，路径改进自适应路由）**的源代码。PIAR 面向 Dragonfly 网络设计，相关论文发表于 **IEEE CLUSTER 2025**。本实现基于周期精确的互连网络模拟器 BookSim 2.0。

## 项目简介

Dragonfly 拓扑具有良好的可扩展性、较低的网络直径和较高的成本效率，被广泛认为是下一代百亿亿次级超级计算系统中很有前景的互连网络。自适应路由是充分发挥 Dragonfly 网络性能的重要技术。

传统 **UGAL** 路由使用 Valiant 路由构造非最短路径，但可能引入不必要的跳数，增加平均路径长度、网络时延和流量负载。此外，主要依赖局部拥塞信息进行决策，可能无法准确反映整条路径上的拥塞状态。

**PIAR** 在选择路径时同时考虑局部和全局通道状态，并优先选择跳数较少的非最短路径，从而减少不必要的绕行并提升网络整体性能。

## 主要特性

- 面向 Dragonfly 网络的 PIAR 自适应路由实现
- 综合局部与全局通道状态进行路径选择
- 优先选择跳数较少的非最短路径
- 提供最短路由和 PIAR 的对比配置文件
- 基于 BookSim 的周期精确仿真

## 仓库结构

```text
.
├── doc/        # BookSim 文档
├── runfiles/   # 其他实验配置与运行脚本
├── src/        # BookSim 与 PIAR 源代码
│   └── configs/
│       ├── dragonflynew_uniform_min.conf
│       └── dragonflynew_uniform_piar.conf
├── utils/      # 实用脚本
├── README.md
├── README_CN.md
└── LICENSE.md
```

## 编译 BookSim

### 安装依赖

编译需要 C/C++ 工具链、GNU Make、Flex 和 Bison。在 Ubuntu 或 Debian 上，可以执行：

```bash
sudo apt update
sudo apt install build-essential flex bison
```

其中，Flex 用于生成 BookSim 配置文件解析器的词法分析部分，Bison 用于生成语法分析部分。

### 克隆并编译

```bash
git clone https://github.com/zhwang1224/PIAR_CLUSTER-2025.git
cd PIAR_CLUSTER-2025/src
make
```

编译成功后，`src/` 目录中会生成 `booksim` 可执行文件。可以使用以下命令检查：

```bash
test -x booksim && echo "BookSim 编译成功。"
```

如需完全重新编译，可以执行：

```bash
make clean
make
```

## 运行示例

以下命令均在 `src` 目录中执行。

运行最短路由基线：

```bash
./booksim configs/dragonflynew_uniform_min.conf
```

运行 PIAR 路由：

```bash
./booksim configs/dragonflynew_uniform_piar.conf
```

基线配置使用 `routing_function = min` 和 2 个虚通道；PIAR 配置使用 `routing_function = PIAR` 和 4 个虚通道。拓扑规模、流量模式、链路时延和注入率等参数可以在相应的 `.conf` 文件中修改。

BookSim 也支持通过命令行临时覆盖配置参数。例如：

```bash
./booksim configs/dragonflynew_uniform_piar.conf injection_rate=0.05
```

如果在仓库根目录运行，则使用：

```bash
./src/booksim src/configs/dragonflynew_uniform_piar.conf
```

## 常见问题

- 提示 `flex: No such file or directory`：安装 `flex` 软件包。
- 提示 `bison: No such file or directory`：安装 `bison` 软件包。
- 提示 `g++: No such file or directory`：安装 `build-essential`，或安装当前 Linux 发行版对应的 C/C++ 工具链。
- 修改源代码后编译报错：先执行 `make clean`，再重新执行 `make`。

## 引用

如果本项目对你的研究有帮助，请引用我们的论文：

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

## 关于 BookSim

[BookSim](https://github.com/booksim/booksim2) 是一款周期精确的互连网络模拟器，最初配合 *Principles and Practices of Interconnection Networks* 一书开发。BookSim 2.0 支持多种拓扑与路由算法，并提供丰富的路由器微架构配置选项。

如果研究工作使用了 BookSim，也请引用：

> Nan Jiang, Daniel U. Becker, George Michelogiannakis, James Balfour, Brian Towles, John Kim, and William J. Dally. “A Detailed and Flexible Cycle-Accurate Network-on-Chip Simulator.” In *Proceedings of the 2013 IEEE International Symposium on Performance Analysis of Systems and Software*, 2013.

## 许可证

许可证信息请参阅 [LICENSE.md](LICENSE.md)。
