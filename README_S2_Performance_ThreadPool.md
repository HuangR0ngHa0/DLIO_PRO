# EPIC[S2] 运行性能优化复盘（策略二）

> 主题：用“固定线程池 + 有界队列 + 背压策略 + 可观测指标”替代高频路径中的 `detach/std::async`，控制抖动与积压。

---

## 1. 优化总览（原因 / 方式 / 效果）

1. 线程模型收口

    问题：高频路径中临时线程创建不可控，过载时存在抖动风险。

    方案：新增通用线程池 + 固定worker。

    效果：每帧可能启动后台线程 → 所有关键后台任务进入固定worker池。

2. 有界队列与背压

    问题：需要避免任务无限堆积。

    方案：引入 Reject / DropOldest / Block(timeout) 策略。

    效果：过载行为不明确 → 过载行为可预测、可配置。

3. 单池改双池

    问题：低优先级任务可能干扰主发布。

    方案：拆分 PublishPool 和 ObsPool。

    效果：混跑争抢 worker → 主发布与观测任务隔离。

4. submap调度统一

    问题：std::async 路径绕开统一背压。

    方案：新增 submap_pool_ + scheduleSubmapBuild()。

    效果：submap不在统一有界控制中 → submap进入有界单worker队列。

5. 指标体系补齐

    问题：仅看频率难定位瓶颈位置。

    方案：增加池统计 + stage耗时。

    效果：无法区分“排队慢”还是“执行慢” → 可见 queue_wait / exec / e2e。

6. 自动化 benchmark

    问题：手工测量重复成本高。

    方案：新增交互式脚本 dlio_bag_benchmark.py。

    效果：手工记录、难复现 → 一键采集 CSV/JSON、可对比 1x/2x。

---

## 2. 具体优化明细

### 2.1 通用线程池组件

文件：

- `include/dlio/thread_pool.h`
- `src/dlio/thread_pool.cc`

能力：

- 固定 worker 数
- 有界队列（`maxQueueSize`）
- `enqueue(std::function<void()>, OverflowPolicy, timeout)`

背压策略：

- `Reject`：队列满直接拒绝
- `DropOldest`：丢最旧任务，保最新任务
- `Block`：等待空位（支持超时）

---

### 2.2 线程池统计与周期输出

线程池统计字段：

- `enqueued`
- `rejected`
- `dropped`
- `block_timeout`
- `peak_depth`

接口：`getStats()` / `resetStats()`。

Odom 节点每 30s 输出：

- `[DLIO][PublishPool] ...`
- `[DLIO][ObsPool] ...`
- `[DLIO][SubmapPool] ...`

---

### 2.3 双池隔离（主发布池 + 观测池）

文件：

- `include/dlio/odom.h`
- `src/dlio/odom.cc`

1) `PublishPool`（`thread_pool_`）

- 默认 worker：`2`
- 参数：`~dlio/publish/queue_capacity`（默认 `4`）
- 任务与策略：
  - deskewed/path/TF 发布：`DropOldest`（默认，可切 `Reject`）
  - keyframe 发布：`Block + timeout`（默认 10ms）

2) `ObsPool`（`obs_pool_`）

- worker：`1`
- 参数：`~dlio/observe/queue_capacity`（默认 `2`）
- 任务与策略：
  - `computeMetrics`：`DropOldest`
  - `debug`：`DropOldest`

优化原因：观测任务“要最新不要旧”，且不应阻塞主发布任务。

---

### 2.4 submap 主路径迁移（`std::async` -> 有界线程池）

当前实现：

- `submap_pool_`：单 worker，默认队列容量 `1`
- 调度入口：`scheduleSubmapBuild(const State&, bool wait_until_done)`
- 状态标志：`submap_build_running_` / `submap_build_ready_`

关键行为：

- 同时最多一个 submap 构建在运行
- 队列有上限，不会无限排队
- 首帧可同步等待，后续异步触发

---

### 2.5 stage 级耗时指标（queue wait / exec / e2e）

新增输出（每 30s）：

- `[DLIO][Timing][publish] avg_queue_wait / avg_exec / avg_e2e`
- `[DLIO][Timing][observe] avg_queue_wait / avg_exec`
- `[DLIO][Timing][submap] avg_queue_wait / avg_exec / avg_e2e`

定位意义：

- `queue_wait` 高：排队压力大（容量/worker不足）
- `exec` 高：计算阶段重（算法或数据量问题）
- `e2e` 高：端到端时延高（用户可感知）

口径说明：

- `e2e` 统一使用同一进程内 `steady_clock` 计算（从任务入队到任务执行完成），
  避免 bag 时间戳与系统/仿真时间基不一致导致的假大值。

---

### 2.6 退出流程安全化

析构时统一回收：

- `thread_pool_->stop()`
- `obs_pool_->stop()`
- `submap_pool_->stop()`

避免进程退出时残留任务。

---

### 2.7 bag benchmark 自动化脚本（交互式）

文件：

- `scripts/dlio_bag_benchmark.py`

设计约束（按需求）：

- **主程序手动启动**（脚本不启动/停止 `roslaunch`）
- **人机交互选择模式**：`1x / 2x / 1x->2x / 自定义速率`
- 并行采集（低干扰，1Hz）：
  - topic 频率：`odom/deskewed/path`
  - `/rosout`：`PublishPool/ObsPool/SubmapPool/Timing`
  - `psutil`：DLIO 进程 CPU/内存
- 单屏刷新可视化 + 自动输出：
  - `timeline.csv`（按秒时间序列）
  - `summary.json`（汇总 + 1x/2x 对比）

---

## 3. 参数清单（策略二）

- `~dlio/publish/worker_count`（默认 `2`）
- `~dlio/publish/queue_capacity`（默认 `4`）
- `~dlio/publish/drop_oldest`（默认 `true`）
- `~dlio/publish/block_timeout_ms`（默认 `10`）
- `~dlio/observe/queue_capacity`（默认 `2`）
- `~dlio/submap/queue_capacity`（默认 `1`）

---

## 4. 优化前后效果（已观测）

### 4.1 功能/稳定性

- 输出频率稳定：
  - `odom` ≈ `100 Hz`
  - `deskewed/path` ≈ `20 Hz`
- 池统计在当前负载下可达到：
  - `rejected=0`
  - `dropped=0`
  - `block_timeout=0`
  - `peak_depth=1`

结论：当前测试负载下无拥堵，系统稳定。

### 4.2 关于“线程总数是否下降”

策略二核心收益是：

- **限制线程创建模式与队列上限**
- **定义过载行为**
- **提升可观测性**

并非强制降低总线程数。总线程数仍显著受 OpenMP 和第三方并行库影响，因此“总线程不明显下降”是预期现象，不代表优化无效。

### 4.3 最新 2x bag benchmark 结果解读

基于交互式脚本 `scripts/dlio_bag_benchmark.py` 对真实 bag 做 `2.0x` 回放，得到如下代表性窗口：

- `PublishPool enqueued=604, rejected=0, dropped=0, block_timeout=0, peak_depth=2`
- `ObsPool enqueued=1190, rejected=0, dropped=0, block_timeout=0, peak_depth=1`
- `SubmapPool enqueued=595, rejected=0, dropped=0, block_timeout=0, peak_depth=1`
- `Timing[publish] avg_queue_wait=0.020 ms, avg_exec=1.286 ms, avg_e2e=1.306 ms`
- `Timing[observe] avg_queue_wait=0.026 ms, avg_exec=0.155 ms`
- `Timing[submap] avg_queue_wait=0.016 ms, avg_exec=0.240 ms, avg_e2e=0.255 ms`

这组数据说明：

1. **三池均无拥塞**
  - `rejected=0 / dropped=0 / block_timeout=0` 表明当前 `2x` bag 负载下，尚未触发任何背压丢弃或超时。

2. **排队等待几乎可以忽略**
  - 三类任务的 `avg_queue_wait` 都在 `0.01 ~ 0.03 ms` 量级，说明 worker 基本可以“来一个做一个”。

3. **主发布链路稳定**
  - `PublishPool peak_depth=2`，其余池峰值仅为 `1`，表明即便在 `2x` 回放下，主发布池也只出现了轻微排队，没有形成积压趋势。

4. **当前瓶颈不在调度层**
  - `avg_exec` 仍然明显大于 `avg_queue_wait`，说明现在系统主要消耗在任务执行本身，而不是线程池排队。

5. **策略二目标达成**
  - 这说明“固定 worker + 有界队列 + 背压策略 + 指标观测”已经在真实 bag 回放中发挥作用，系统处于可控、可解释状态。

补充说明：

- `avg_e2e` 现已统一按进程内 `steady_clock` 统计，口径为“任务入队到执行完成”，可直接用于比较不同回放倍率下的调度总耗时。
- bag 尾段如果出现点云不足或回放结束，`topic_hz` 可能短时下探到 `0`，属于数据源结束或无效帧，不应误判为线程池异常。

---

## 5. 仍需持续完善

- 使用真实数据集完成标准 bag `1x/2x` 对比报告沉淀（持续收集样本）。
- 如目标改为“显著降低总线程”，需另行引入 OpenMP 线程上限策略（不属于本策略二主目标）。

---

## 6. 检验优化的操作流程（可直接执行）

### 6.1 编译

```bash
cd ~/dlio_ws
catkin_make -j4
```

### 6.2 启动主程序（手动）

```bash
source ~/dlio_ws/devel/setup.bash
roslaunch direct_lidar_inertial_odometry dlio.launch
```

### 6.3 快速功能验证（合成流）

> 说明：这里的“终端A/B/C”是**手工兜底观察方式**，用于快速定位问题。
> 对于 bag 回放场景，频率/池统计/Timing/CPU 内存已经集成在 `dlio_bag_benchmark.py`（见 6.4）。

终端A（压测输入）：

```bash
python3 /tmp/dlio_test_publish2.py
```

终端B（输出频率）：

```bash
source ~/dlio_ws/devel/setup.bash
rostopic hz /dlio/odom_node/odom /dlio/odom_node/pointcloud/deskewed /dlio/odom_node/path
```

终端C（观察池与耗时日志）：

```bash
source ~/dlio_ws/devel/setup.bash
rostopic echo /rosout | grep -E "\[DLIO\]\[(PublishPool|ObsPool|SubmapPool|Timing)\]"
```

验收点：

- 频率稳定（odom≈100Hz，deskewed/path≈20Hz）
- `rejected/dropped/block_timeout` 不持续恶化
- timing 指标可持续输出

### 6.4 bag 回放验证（交互式自动化）

> 前提：主程序已手动启动（6.2）

```bash
python3 ~/dlio_ws/src/direct_lidar_inertial_odometry/scripts/dlio_bag_benchmark.py
```

按提示选择：

- `1`：仅 1x
- `2`：仅 2x
- `3`：1x -> 2x
- `4`：自定义速率

输出目录：

- `~/dlio_ws/benchmark_results/<timestamp>/timeline.csv`
- `~/dlio_ws/benchmark_results/<timestamp>/summary.json`

最终验收：

- 队列峰值、drop/reject/block_timeout
- stage 平均 queue wait/exec/e2e
- 1x 与 2x 的输出频率和时延对比

### 6.5 将当前策略推送到 GitHub 新分支（手动操作流程）

> 这里不由脚本自动执行，按下面步骤手动完成即可。

1. 先查看当前改动

```bash
cd ~/dlio_ws
git status
git diff -- src/direct_lidar_inertial_odometry
```

2. 从当前分支创建一个新分支（示例名可自行调整）

```bash
git checkout -b feat/s2-threadpool-bounded-queues
```

3. 把本次策略二相关文件加入暂存区

```bash
git add \
  src/direct_lidar_inertial_odometry/include/dlio/thread_pool.h \
  src/direct_lidar_inertial_odometry/src/dlio/thread_pool.cc \
  src/direct_lidar_inertial_odometry/include/dlio/odom.h \
  src/direct_lidar_inertial_odometry/src/dlio/odom.cc \
  src/direct_lidar_inertial_odometry/scripts/dlio_bag_benchmark.py \
  src/direct_lidar_inertial_odometry/README_S2_Performance_ThreadPool.md
```

4. 再确认一次提交内容

```bash
git diff --cached --stat
git diff --cached
```

5. 提交

```bash
git commit -m "feat: add bounded thread pools and benchmark tooling for dlio"
```

6. 推送到远端新分支

```bash
git push -u origin feat/s2-threadpool-bounded-queues
```

7. 到 GitHub 上创建 Pull Request

- base 选择你的目标主分支（如 `main` / `master` / 开发分支）
- compare 选择 `feat/s2-threadpool-bounded-queues`
- PR 描述建议包含：
  - 优化原因
  - 线程池/有界队列/背压策略改动点
  - bag benchmark 结果摘要
  - 已知限制（如 OpenMP 线程数未纳入本次目标）

---

## 7. 一句话结论

策略二已把 DLIO 的后台任务从“临时线程 + 不可预测排队”升级为“固定 worker + 有界队列 + 明确背压 + 可观测指标 + 自动化验证”的可控体系，核心目标达成。
