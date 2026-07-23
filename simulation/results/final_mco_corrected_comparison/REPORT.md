# MCO 三算法修正对照与提速消融

## 结论

在相同 `1.20 m/s` 执行上限、同一 MCO 地图、同一车辆和 LiDAR、同一
`340 s` 时限以及 seeds 11/29/47 下：

- 原始 `battle_fast2` 为 `0/3` 完圈、`3/3` 碰撞；
- 部署前顺序式 Slash-MARC 为 `1/3` 完圈、`0/3` 碰撞；
- 当前 Slash-MARC Joint v4 为 `3/3` 完圈、`0/3` 碰撞。

因此 Joint v4 的可验证提升是完赛率和碰撞结果，并且相对旧 Slash-MARC
缩短了有效的完成时间。Battle 没有有效圈时，不能给它虚构圈时后再声称
Joint v4 的圈时更快。若只比较 Battle 碰撞前的移动速度，Battle 的
`1.193 m/s` 仍高于 Joint v4 的 `0.693 m/s`。

## 修正后的三方结果

| 控制器 | 完圈 | 碰撞 | 平均圈时 | 平均进度 | 平均实速 | 平均横误 | 规划 P95 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 原始 Battle | 0/3 | 3/3 | 无有效圈 | 64.803 m | 1.193 m/s | 0.161 m | 8.971 ms |
| 旧顺序式 Slash-MARC | 1/3 | 0/3 | 285.750 s（仅完圈回合） | 140.186 m | 0.483 m/s | 0.242 m | 9.710 ms |
| Slash-MARC Joint v4 | 3/3 | 0/3 | 276.187 s | 178.944 m | 0.693 m/s | 0.268 m | 12.139 ms |

逐 seed 的终止结果：

| 控制器 | Seed 11 | Seed 29 | Seed 47 |
|---|---|---|---|
| 原始 Battle | 52.31 s / 64.803 m 碰撞 | 52.33 s / 64.803 m 碰撞 | 52.33 s / 64.803 m 碰撞 |
| 旧顺序式 Slash-MARC | 340 s / 117.578 m 超时 | 285.75 s 完圈 | 340 s / 124.036 m 超时 |
| Joint v4 | 270.82 s 完圈 | 281.61 s 完圈 | 276.13 s 完圈 |

Joint v4 的三次最大规划耗时均低于 `30 ms`，低于本基准的 `100 ms`
控制周期。它相对旧顺序式版本把完圈率从 `33.3%` 提高到 `100%`；在唯一
双方都完圈的 seed 29 上，圈时缩短 `4.14 s`。另外两个 seed 中旧版在
`340 s` 内均未完圈，而 Joint v4 分别在 `270.82 s` 和 `276.13 s` 完成。

## 基准兼容修正

第一次三方运行中，冻结旧版 `PlanResult` 没有联合版本新增的
`speed_limit` 和 `joint_score` 字段，适配器错误地把缺字段当成控制器错误。
修正后的适配器仅对这两个不可用诊断值记录 `NaN`，不改变冻结规划器的命令。
已加入回归测试，防止该兼容问题再次把旧算法误报为零帧失败。

原始 Battle 与 Joint v4 数据见
[原三方自动报告](../final_three_way_v4_mco_3seeds_340s/REPORT.md)；其中旧
Slash-MARC 一列受上述旧适配器错误影响，不能使用。修正后的旧 Slash-MARC
数据见[兼容补跑报告](../final_slash_marc_legacy_compat_mco_3seeds_340s/REPORT.md)。

## 安全提速消融

所有候选均保持 `hard_stop_distance=0.55 m` 和
`visibility_margin=0.22 m`。seed 11 初筛结果如下：

| 参数覆盖 | 结果 | 相对生产 v4 |
|---|---|---|
| 生产 v4：`acceleration_slew=0.8` | 270.82 s 完圈 | 基线 |
| `reactive_speed_cap=0.9` | 276.39 s 完圈 | 慢 5.57 s |
| `joint_horizon_s=0.9` | 340 s / 117.58 m，未完圈 | 淘汰 |
| `joint_horizon_s=0.8` | 340 s / 80.56 m，未完圈 | 淘汰 |
| `acceleration_slew=1.0` | 340 s / 140.27 m，未完圈 | 淘汰 |
| `acceleration_slew=1.3` | 251.84 s 完圈 | seed 11 改善 |
| `acceleration_slew=1.6` | 340 s / 167.09 m，未完圈 | 淘汰 |

`acceleration_slew=1.3` 随后通过 3/3 无碰撞完圈，但三 seed 平均圈时为
`278.06 s`，比生产 v4 的 `276.19 s` 慢 `0.68%`；平均实速只由
`0.6930` 提高到 `0.6990 m/s`，且停车比例、路径长度和横向误差均变差。
因此没有部署该参数。完整候选数据见
[A=1.3 三 seed 报告](../speed_candidate_v4_A130_mco_3seeds_340s/REPORT.md)。

三 seed 的 selected-row 限速归因显示：低置信度模式帽约占 `36%`，加速斜率
约占 `28%`，视距约占 `26%`；横向加速度上限几乎从未成为直接最小项。
但直接放宽前三项会改变进入窄弯时的轨迹分支和恢复时序，实测并没有稳定
缩短圈时。生产 v4 因而保留：

```yaml
reactive_speed_cap: 0.80
acceleration_slew: 0.80
joint_horizon_s: 1.0
hard_stop_distance: 0.55
visibility_margin: 0.22
```

## 范围边界

这些结果只运行 planner core，没有启动 ROS 图，也没有纳入 arm、mux、
watchdog、applied-feedback 或实车执行链。结果证明的是该固定仿真口径下的
有限样本表现，不是全局无碰撞、全局无死锁或实车安全证明。
