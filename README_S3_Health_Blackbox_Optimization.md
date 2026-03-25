# S3 优化总结：健康监控最小化 + 黑匣子策略

## 背景与目标
本次 S3 迭代聚焦“最小闭环监控”：
- detect（检测）
- report（上报）
- degrade（降级）

在不引入复杂状态机的前提下，解决离线 bag 场景下误报过多、故障留痕不足、黑匣子目录命名不直观等问题。

---

## 主要改动

### 1) 健康状态收敛为最小模型
- 状态仅保留 `RUN` / `DEGRADED`。
- 故障检测项保留：
  - `DT_OUT_OF_BOUNDS`
  - `TIME_SYNC_ERROR`
  - `STAMP_NOT_MONOTONIC`
  - `FRAME_MISMATCH`

### 2) IMU `dt` 去抖（核心）
为解决“单次抖动即降级”问题，新增连续越界门限：
- 参数：`health.imu_dt_low_oob_consecutive_limit`（默认 10）
- 逻辑：
  - 当 `dt < imu_dt_min`：连续计数 +1
  - 连续次数 < N：仅记录告警，不降级
  - 连续次数 >= N：触发降级、更新故障状态并落盘黑匣子
  - 一旦 `dt` 回到正常区间：连续计数清零

### 3) 黑匣子策略轻量化
- 仅在触发故障降级时落盘（支持冷却节流）。
- 每次事件输出：
  - `summary.json`
  - `timeline.csv`
- 参数：
  - `blackbox.enabled`
  - `blackbox.output_dir`
  - `blackbox.dump_cooldown_sec`

### 4) 黑匣子目录命名修正
- 目录名时间从“传感器事件时间（bag 时间）”改为“系统墙钟时间”。
- 解决回放老数据时目录总显示历史年份（如 2021）的问题。
- 同时在 `summary.json` 中新增 `dump_wall_time` 字段，保留实际落盘时刻。

---

## 当前建议参数（离线 bag 场景）
`cfg/params.yaml`：
- `health.imu_dt_min: 0.0003`
- `health.imu_dt_max: 0.02`
- `health.imu_dt_low_oob_consecutive_limit: 10`
- `health.time_sync_tolerance: 0.05`
- `health.clear_grace_sec: 1.0`
- `blackbox.dump_cooldown_sec: 5.0`

---

## 结果与效果
- 编译通过（`catkin_make -j4`）。
- 相较早期阈值（如 `imu_dt_min=0.002`）导致的大量误触发，
  在 `imu_dt_min=0.0003` + 连续越界门限后，误报显著降低。
- 黑匣子事件目录命名可直接反映当前运行时间，便于排查。

---

## 回归验证建议
1. 启动节点后重放 bag。
2. 观察是否仍出现高频 `DT_OUT_OF_BOUNDS` 降级。
3. 检查黑匣子目录生成频率是否与 `dump_cooldown_sec` 一致。
4. 对比轨迹稳定性与退化触发次数，必要时微调：
   - 更稳健：增大 `imu_dt_low_oob_consecutive_limit`
   - 更敏感：减小 `imu_dt_low_oob_consecutive_limit`

---

## 备注
S3 目标是“可维护、可解释、可落盘”的最小监控闭环；若后续需要，可在不破坏当前框架的前提下扩展更精细的统计触发策略（例如时间窗越界率阈值）。
