# 四车 B → A1 → B 仿真验收

本实验使用 ROS 1 Noetic、C++17、10 Hz 执行步长和四辆仿真车。一次运输在 B 卸货完成后计数。单轮 250 分钟为 150,000 拍，五个种子分别从头跑完。不得拼接或用其他种子的成绩替代失败轮次。

## 五轮结果

代码版本 `e1c113934e2247d7585aac3230b9f5d5e1461ce5`。同一版程序和路径目录在独立 ROS master 上运行，无中途重启或人工干预。WSL 构建目录只同步源码，日志中的 `commit=unknown` 由验收包内的 `revision.txt` 补充标识。

|种子|V0|V1|V2|V3|完成运输|单车最长无进展 (s)|全队最长无进展 (s)|
|---|---:|---:|---:|---:|---:|---:|---:|
|2026|104|106|109|103|422|112.8|5.1|
|2027|111|103|107|102|423|115.2|5.1|
|2028|107|109|107|105|428|102.9|5.1|
|2029|107|104|108|107|426|117.4|5.1|
|2030|103|104|106|100|413|118.1|5.1|

五轮均为 PASS，每轮 150,000 拍，实际碰撞、硬护栏介入和求解冻结均为零。累计完成 2,112 次运输，合计覆盖 66 个 B 货位。独立复核 300 万条车辆状态，按任务和路径进展重算的最长等待与日志一致。最接近失活界限的是种子 2030 的 V1 在 B39 等待出库，第 49,724 拍时只剩 1.9 秒余量。结论限于这五组仿真。

自动测试 20 项全部通过。种子 2026 重复批跑前 2,400 拍的轨迹逐字节一致。定时仿真与批跑在第 1,250 至 2,400 拍的 747 条状态与决策样本一致。独立的双车和三车离线回放通过校验并取得回接资格，未向运动节点下发，五轮正式验收未触发联合优化。

## 退让制动复核

旧版 `2c27392` 的种子 2029 在第 107,666 拍因 A1 退让使用 5 mm 到位容差，V0 的速度由 0.0487749 m/s 直接降至零。仿真改为按精确退让目标到位，实车容差保持不变。重跑后，该处速度依次为 0.0487749、0.0187749、0 m/s，到达路径进度 5.430 m 后再恢复前行。检查加减速度时取相邻两拍速率差除以 0.1 s，CSV 输出舍入容差为 0.0001 m/s²。

## 复现步骤

在具备项目依赖的 catkin 工作区根目录执行，先加载 ROS 环境。编译范围须包含 forklift_map、forklift_planner、sandbox_msgs 和 forklift_nlp_recovery。每组使用独立输出目录，下面的命令按顺序运行。

```bash
set -e
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON
catkin_make tests
(cd build && ctest -E _run_tests --output-on-failure)
source devel/setup.bash
out=$(mktemp -d "$HOME/forklift-acceptance-XXXXXX")
echo "$out"
mkdir -p "$out/catalog" "$out/audit"
roslaunch forklift_planner multi_vehicle_batch.launch minutes:=0.02 \
  debug_log_dir:="$out/catalog" a1_cycle_catalog_file:="$out/paths.yaml"
roslaunch forklift_planner path_curvature_audit.launch \
  output_dir:="$out/audit" catalog_file:="$out/paths.yaml"
for seed in 2026 2027 2028 2029 2030
do
  mkdir -p "$out/$seed"
  roslaunch forklift_planner multi_vehicle_batch.launch minutes:=250 \
    acceptance:=true record_trace:=true random_seed:="$seed" \
    a1_cycle_catalog_file:="$out/paths.yaml" debug_log_dir:="$out/$seed" \
    >"$out/$seed/launch.log" 2>&1
  grep BATCH_AUDIT "$out/$seed"/run_*/summary.log
  grep -F 'result=PASS failure=none tick=150000 hard_guard=0' "$out/$seed"/run_*/summary.log
done
```

生成目录的短运行只用于准备路径。正式验收前检查 `a1_path_curvature_audit.yaml` 两个方向各 66 条、无拒绝路径，无曲率越界和圆弧兜底。`a1_motion.csv` 应有 132 条且每条 pass 均为 1，换向次数与停车次数一致。几何检查使用 0.143 m 轴距和 0.40 rad 转角设计值，转向速率上限 0.25 rad/s。空间曲率变化率不能直接当作时间转向速率。

## 结果核对

- `acceptance:=true` 默认启用恢复节点。一次硬护栏触发、实际车体重叠、单车 120 秒或全队 60 秒无净进展、恢复超时、运行中断均判失败。求解期间单独累计墙钟等待，90 秒内没有可执行轨迹则退出并记失败。
- `BATCH_AUDIT` 记录实际 tick、仿真秒数、墙钟秒数、等待求解次数、碰撞和护栏计数、每车最长无进展秒数及已完成任务。核对 `[END]` 和 `[VEHICLE_RESULT]`，不能只看 roslaunch 返回码。旧字段 `deadlock` 表示有车等待超过 25 秒的统计窗口，确认的等待环与回退看 `deadlock.log`。
- `trace.csv` 每拍四条记录。回退、重新规划和动作刷新不重置进展，原任务同一路段沿路径超过记录高点至少 1 mm 才更新。正常装卸各最多扣除 5 秒。详细诊断日志采用窗口和事件归档，逐拍轨迹用于全程复核。
- 仿真 A1 预约时域为 45 秒，防饥饿阈值为 1 次。实车仍为 25 秒和 3 次。普通 TTC 停车偏置保留原有效值 −0.50 秒。仿真分段接近需要已有预约、原停止线和整段扫掠净空，不能替代单一通行权。
- 新建仿真预约时，达到防饥饿阈值且被跳过次数并列最高的可达候选，按连续静止等待时长、预计到达时间和原平局规则排序。正常装卸、滚动预测和仍在行驶的减速时段不计入静止等待。原预约不会因为等待时间发生变化而撤销。
- 预约车辆与当前出站车的冻结冲突段已通过、出站优先前缀结束、剩余路径无车体冲突时，解除该车对的等待约束。其他车对继续受各自的停止线约束，最后一段清空后才交接通行权。
- 联合优化软终点只作为回接的起点。单独的欧拉连接段、全部车身扫掠、任务路径与进展检查均通过才可执行。报告中的 `execution_publish_eligible` 只代表发布资格，实际执行与恢复应核查 `NLP_EXEC`、`NLP_FINISH` 和后续任务计数。

实车标定、控制器跟踪误差和制动延迟没有通过本实验验证。
