# B2 深度匹配 AUC 判定

仅替换 B2 的几何证据判定，B3/B4、主特征提取、匹配、位姿优化不改。
旧配置默认仍使用 `background_mad`，旧 CSV 列保持不变。

## 采集和影子运行

在现有实验配置的副本中加入下面这些键（避免重复键）：

```yaml
B2.Geometry.Decision.Method: background_mad
B2.Geometry.AUC.Enable: 1
B2.Geometry.AUC.MaxDepthDifferenceMeters: 0.10
B2.Geometry.AUC.MinLocalBackground: 10
B2.Geometry.AUC.MinCoverage: 0.90
B2.Geometry.AUC.MinEffectiveBackground: 10
```

同时开启原有 B2 几何判定及 CSV 输出。上面的深度匹配参数是起始设置，
需要检查覆盖率和深度分布，不是已验证的最佳值。未提供定标阈值时仅采集指标，
`auc_geometry_state` 为 `GEOM_NOT_EVALUATED`（可靠性失败时为 `GEOM_UNRELIABLE`），
旧方法继续驱动 B3/B4。

每个有效实例点与深度差严格小于最大深度差的背景点比较，使用三角深度权重。
每个覆盖的实例点权重相同，残差相等时计半分。米制差是各实例点残差减去
对应背景加权中位数，再取实例中位数；保留负值。覆盖率不足、覆盖点数不足、
背景总数不足或背景有效样本量不足均不做硬判定。背景点按 MapPoint ID 去重；
重复使用同一批背景不会增加独立点数或有效样本量。

有效样本量是背景累计归一化权重的 `1 / sum(w*w)`，只描述权重集中程度，
不意味着点或相邻帧独立，也不产生 Mann–Whitney 检验 p 值。

开启 `B2.Debug.SaveFeatureCsv` 后新增 `b2_background_residuals.csv`，保存背景
MapPoint ID、当前深度及米制残差。实例 CSV 追加 AUC、米制差、覆盖率、背景复用
诊断、可靠性、旧方法及新方法结果、实际采用阈值。原有逐匹配 CSV 已包含实例深度
及残差。`b2_metadata.txt` 记录匹配参数和算法版本。

## 静止零分布定标

人工标注真实静止的实例帧；序列名称和旧 B2 STATIC 均不能替代真值。
标签 CSV 格式如下，路径相对于标签文件；`moving` 可用于报告，但不拟合静止基线：

```csv
evidence_csv,frame_id,instance_id,label
run_01/b2_evidence_XXX/b2_instance_evidence.csv,100,0,static
run_01/b2_evidence_XXX/b2_instance_evidence.csv,101,0,moving
```

运行 `python3 tools/calibrate_b2_auc.py --help` 查看参数。
必须传入 `--labels`、`--output` 和 `--minimum-delta-gap-m`。
最后一项是运动米制差门槛相对静止上界的最小间隔，应按任务要求选择，不能凭空
由 AUC 推出。工具默认使用静止 AUC/米制差各自的 p95 作为静止候选上界，p99
作为运动门槛起点，并保持两侧门槛严格分离；输出 YAML 配置片段及 JSON 来源报告。
若静止 AUC 上界饱和到 1，工具拒绝生成无法分离的阈值。

这是全局定标首版。深度、实例样本量、帧间隔及位姿质量改变时，必须检查基线适用性。
按连续片段/独立场景划分定标集和验证集，不要随机拆相邻帧；同一视频重复运行
不能替代独立场景。分别取两个 p95 不保证联合规则误差恰为 5%。

## 对照与启用

将生成的 YAML 键合并到配置副本中，保留 `Method: background_mad` 先做带阈值
的影子对照。验证真静止保留率、误运动率、真运动误静止率、B4 P→D 比例与延迟，
再检查实际跟踪失败率、轨迹覆盖率、ATE/RPE。

切换时仅将 `B2.Geometry.Decision.Method` 改为 `depth_matched_auc`：

- 共享可靠性或深度匹配检查失败 → `GEOM_UNRELIABLE`。
- AUC 和米制差同时达到运动门槛 → `GEOM_MOVING_CANDIDATE`。
- AUC 和米制差同时不超过静止上界 → `GEOM_STATIC_CANDIDATE`。
- 其余 → `GEOM_UNCERTAIN`。

没有合法定标阈值时，新方法拒绝启动。静止候选表示与静止基线相容，不能单独
证明静止；B4 仍处理时序状态。本次不把 r2D 接入决策。
