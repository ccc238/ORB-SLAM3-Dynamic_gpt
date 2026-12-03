# ORB-SLAM3 统一 RGB-D 运行链路分析与一致性校验报告

- 分析对象：`/home/aaa/ORB-SLAM3_original0` 当前工作区（含未提交修改与新增文件）
- 运行入口：`python3 tools/run_config.py configs/unified_rgbd.yaml`
- 运行产物：`build_static_quality/bin/ablation_sequence` + `build_static_quality/lib/libORB_SLAM3.so`
- 基线提交：`0576169`（2026-11-07，`feat: 为精细位姿优化加入静态质量加权`）+ 未提交 AUC 改动
- 校验日期：2026-11-21

---

## 1. 结论摘要

### 1.1 可运行性

| 校验项 | 结果 |
|---|---|
| `run_config.py --dry-run` 路径/类型预检 | 通过 |
| 实际入口命令（30 帧探针，当前工作区） | 通过：`exit_code=0`，30 帧全部 OK，轨迹 30 行、关键帧 7 行 |
| 完整序列运行（866 帧，配置与可执行文件哈希与当前一致） | 通过：`exit_code=0`、`validation_status=0`、轨迹 866 行、关键帧 176 行 |
| 运行日志错误/警告 | 未发现 `ERROR`/`WARNING`；`[RUN] OK=808 RECENTLY_LOST=58 LOST=0` |
| 地图准入审计 | 176 个关键帧、0 个违规观测、0 个未对齐关键帧 |

### 1.2 一致性

| 维度 | 结果 |
|---|---|
| 配置键覆盖 | 214 个配置键全部在源码中有读取点（0 个悬空键） |
| 配置键唯一性 | 214 键全部唯一，无重复键 |
| 源码读取但配置未写的键 | 8 个，均可解释（4 个 AUC 定标阈值按注释留空、2 个旧键迁移路径、1 个旧膨胀键、1 个误报） |
| Mode 3 约束 | 运行时校验通过，日志确认 `mode=TWO_STAGE_ACTION` |
| 未提交改动 vs 构建产物 | `.so` 与可执行文件均晚于所有内容变更源文件；AUC 新字符串已编入 `.so` |
| 轨迹/日志/CSV 数量 | 866/866/176，状态计数与 `frame_timing.csv`、`[RUN]` 行完全一致 |

### 1.3 偏差

共发现 **9 项非阻断性偏差**（5 项低级别：注释失同步、日志文案错误、工程卫生、清单缺失库哈希、预检未覆盖模型路径；4 项信息级：诊断语义、AUC 定标前置条件、无效开关组合、间接头文件依赖），均在 §6.7 列出。**没有发现会导致启动失败、静默降级或结果错误的链路级不一致。**

---

## 2. 工作区与构建基线

### 2.1 Git 工作区

已跟踪但未提交的修改：

| 文件 | 变更内容 |
|---|---|
| [CMakeLists.txt](file:///home/aaa/ORB-SLAM3_original0/CMakeLists.txt) | 新增 `depth_matched_auc_test` 目标 |
| [B2MotionEvidence.h](file:///home/aaa/ORB-SLAM3_original0/include/B2MotionEvidence.h) | 实例增加 AUC 结果、legacy/AUC 双判定、证据充分性；帧增加背景残差快照；新增背景 CSV 流 |
| [DynamicDetector.h](file:///home/aaa/ORB-SLAM3_original0/include/Deep/DynamicDetector.h) | `B2Config` 增加 `DepthMatchedAucConfig auc` |
| [B2MotionEvidence.cc](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc) | AUC 深度匹配判定、影子采集、CSV 列扩展、只读约束 |
| [DynamicDetector.cc](file:///home/aaa/ORB-SLAM3_original0/src/Deep/DynamicDetector.cc) | 允许 `depth_matched_auc` 方法、四阈值完整性校验 |
| [b2_reliability_test.cc](file:///home/aaa/ORB-SLAM3_original0/tools/b2_reliability_test.cc) | AUC 路由/影子/CSV/YAML 校验用例 |
| [run_ablation.py](file:///home/aaa/ORB-SLAM3_original0/tools/run_ablation.py) | 新增 `--build-dir`，从指定构建目录解析 exe 与 `LD_LIBRARY_PATH` |

新增未跟踪文件（运行时相关）：

| 文件 | 作用 |
|---|---|
| [configs/unified_rgbd.yaml](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml) | 统一 RGB-D 配置 |
| [tools/run_config.py](file:///home/aaa/ORB-SLAM3_original0/tools/run_config.py) | 配置解析/预检/启动入口 |
| [include/DepthMatchedAuc.h](file:///home/aaa/ORB-SLAM3_original0/include/DepthMatchedAuc.h) | 深度匹配 AUC 计算与配置校验（header-only） |
| [tools/depth_matched_auc_test.cc](file:///home/aaa/ORB-SLAM3_original0/tools/depth_matched_auc_test.cc) | AUC 单元测试 |
| [tools/calibrate_b2_auc.py](file:///home/aaa/ORB-SLAM3_original0/tools/calibrate_b2_auc.py) | 从带标签证据拟合 AUC 阈值 |
| [tools/test_calibrate_b2_auc.py](file:///home/aaa/ORB-SLAM3_original0/tools/test_calibrate_b2_auc.py) | 定标脚本单元测试 |
| [configs/b2_depth_matched_auc/README.md](file:///home/aaa/ORB-SLAM3_original0/configs/b2_depth_matched_auc/README.md) | AUC 采集/影子运行/定标说明 |

另有 `build_968bacd/`、`build_b2_depth_quality/`、`build_candidate_flow/`、`build_temporary_identity/` 四个构建目录处于未跟踪状态（见 §6.7-F3）。

### 2.2 构建产物

| 产物 | 大小/时间 | SHA-256 |
|---|---|---|
| `build_static_quality/bin/ablation_sequence` | 59,808 B / 2026-11-17 20:13 | `801abe72…ac105a` |
| `build_static_quality/lib/libORB_SLAM3.so` | 2026-11-17 20:12 | `4413988e…f2b8` |
| `build_static_quality/CMakeCache.txt` | `CMAKE_HOME_DIRECTORY=/home/aaa/ORB-SLAM3_original0` | — |
| `build_static_quality/CMakeFiles/ablation_sequence.dir/link.txt` | RPATH 指向本地 `lib` 与 `third_party_ort` | — |

`ldd` 解析结果确认运行时加载的是本工程的 `build_static_quality/lib/libORB_SLAM3.so` 与 `third_party_ort/.../libonnxruntime.so.1.17.3`，无 `not found`。

内容变更源文件的最新时间为 2026-11-09 14:44（`b2_reliability_test.cc`），早于 `.so` 的 2026-11-17 20:12；`src/Tracking.cc` 虽被 touch 到 11-21，但 `git diff HEAD` 为空，内容仍为基线版本，不构成陈旧构建。

### 2.3 外部依赖与数据

| 依赖 | 状态 |
|---|---|
| `Vocabulary/ORBvoc.txt` | 存在（145 MB） |
| `Yolo.ModelPath=/home/aaa/models/yolo/yolo11s-seg.onnx` | 存在（SHA-256 `205e029a…`） |
| `Run.Sequence=/home/aaa/Datasets/TUM/rgbd_dataset_freiburg3_walking_rpy` | 存在 |
| `Run.Associations=…/fr3_walking_rpy_associations.txt` | 存在，866 行 |

---

## 3. 全流程链路

### 3.1 总览

```mermaid
flowchart TD
    A[run_config.py<br/>Run.* 解析与预检] --> B[run_ablation.py<br/>独占输出目录/哈希/环境/超时]
    B --> C[ablation_sequence<br/>关联文件→图像对→帧循环]
    C --> D[ORB_SLAM3::System 构造]
    D --> D1[Settings / Tracking / DynamicDetector 配置解析]
    D --> D2[Vocabulary / Atlas / 关键帧数据库]
    D --> D3[LocalMapping / LoopClosing / Viewer 线程]
    C --> E[TrackRGBD → GrabImageRGBD]
    E --> E1[YOLO 推理 + 实例身份关联]
    E1 --> E2[B2 候选特征提取 + Frame ORB 提取]
    E2 --> E3[语义标注 + 粗阶段策略快照]
    E3 --> F[Track: 粗位姿/粗筛/粗质量]
    F --> G[B2 几何证据 → B3 融合 → B4 时序]
    G --> H[精筛 + TrackLocalMap 位姿优化]
    H --> I[关键帧判定 + 地图准入]
    I --> D3
    C --> J[Shutdown: 线程收敛/汇总/审计]
    J --> K[轨迹/时序/证据 CSV/诊断日志]
```

### 3.2 第一层：`run_config.py`（配置即入口）

[tools/run_config.py](file:///home/aaa/ORB-SLAM3_original0/tools/run_config.py) 只解析 `Run.*` 前缀行，算法键全部交给 C++ 读取：

1. **逐行解析**（`run_settings`，L14-47）：`line.partition(':')` 取键值，值必须是合法 JSON 标量（双引号字符串或整数），重复键直接报错。
2. **精确键集合校验**（L29-37）：必须且只能是 `Run.Mode/BuildDir/Sequence/Associations/OutputRoot/MaxFrames/Viewer/Pace/TimeoutSeconds` 九个键。
3. **类型与取值校验**（L38-46）：`Mode ∈ {rgbd,stereo}`，`MaxFrames ≥ 0`，`TimeoutSeconds > 0`，`Viewer/Pace ∈ {0,1}`。
4. **路径预检**（L63-71）：`BuildDir/bin/ablation_sequence`、`BuildDir/lib/libORB_SLAM3.so`、`Vocabulary/ORBvoc.txt`、关联文件必须存在，序列目录必须存在。
5. **输出目录命名**（L72-73）：`Run.OutputRoot/<config 文件名>_<UTC 时间戳微秒>`，保证每次运行独占目录。
6. **命令拼装**（L74-88）：转调 `run_ablation.py`，`Run.Viewer=0` 不加 `--viewer`，`Run.Pace=0` 追加 `--no-pace`。

> 该层不校验 YOLO 模型路径（见 §6.7-F5），也不解释算法键；这保证了“统一 YAML 只有一个语义所有权”。

### 3.3 第二层：`run_ablation.py`（运行隔离与可复现证据）

[tools/run_ablation.py](file:///home/aaa/ORB-SLAM3_original0/tools/run_ablation.py)：

1. **解析构建目录与可执行文件**（L39-45）：`--build-dir` 默认 `build_yolo11`，`run_config.py` 显式传入 `build_static_quality`。
2. **`--show-masks` 可选改写**（L47-55）：仅在需要实时掩膜时把 `Yolo.ShowMask` 改为 1，并检查图形环境；本次运行未启用。
3. **独占输出目录**（L56-59）：`mkdir(exist_ok=False)`，写入 `effective_config.yaml`。
4. **立体模式关联生成**（L60-76）：RGB-D 模式直接使用传入关联文件，不进入此分支。
5. **组装 C++ 命令**（L77-78）：`ablation_sequence <mode> <vocab> <effective_config> <sequence> <associations> <max_frames> <viewer> <pace>`；`argv` 共 9 个元素（程序名 + 8 个实参），与 [ablation_sequence.cc](file:///home/aaa/ORB-SLAM3_original0/tools/ablation_sequence.cc#L15-L18) 的 `argc==9` 一致。
6. **运行清单**（L79-89）：记录命令、源配置 SHA-256、生效配置 SHA-256、关联文件 SHA-256、可执行文件 SHA-256、YOLO 模型 SHA-256、UTC 开始时间。
7. **动态库环境**（L95-99）：`LD_LIBRARY_PATH = <build>/lib : <onnxruntime>/lib : 原值`。
8. **子进程流式日志**（L100-133）：`cwd=out`，stdout 合并 stderr，逐行落盘 `run.log` 并回显；`select` 轮询 + 超时 `kill`（超时退出码 124）。
9. **结果校验**（L134-146）：写 `exit_code.txt`、统计两条轨迹行数写 `trajectory_line_count.txt`；若非零退出或轨迹为空，`validation_status` 非 0。

> 由于 `cwd=out`，C++ 内部所有相对输出路径（`B2.Debug.OutputDir: "."`、`Yolo.OutputDir: "."`）都自然落在本次运行目录，无需逐项传参。

### 3.4 第三层：`ablation_sequence`（C++ 输入循环）

[ablation_sequence.cc](file:///home/aaa/ORB-SLAM3_original0/tools/ablation_sequence.cc)：

1. **参数与模式**（L20-22）：`stereo|rgbd`，其余报错；`max_frames` 转为 `limit`。
2. **关联文件读取**（L23-35）：每行 `t_left path_left t_right path_right`，支持 `#` 注释；`limit>0` 时提前截断；空文件报错。
3. **可选的运行期开关**（L36-40）：从配置文件读取 `Yolo.ShowMask`、`Experiment.FrameLog`；后者打开 `frame_timing.csv`。
4. **系统构造**（L41）：`ORB_SLAM3::System(vocab, settings, RGBD|STEREO, viewer)`。
5. **帧循环**（L46-69）：
   - RGB-D 用 `cv::IMREAD_UNCHANGED` 读取 RGB 与深度 PNG；
   - `TrackRGBD(left, right, t)` 计时（ms）；
   - 读取 `GetTrackingState()` 累计 OK(2)/RECENTLY_LOST(3)/LOST(4)；
   - `frame_timing.csv` 写 `frame,timestamp,track_ms,state`；
   - 可选实时掩膜预览的 Q/Esc 停止；
   - `pace=1` 时按数据时间戳 sleep（本次 YOLO 推理约 200 ms/帧，远大于 33 ms 帧间隔，实际不产生等待）。
6. **异常安全**（L70）：任何异常先 `Shutdown()` 与关闭预览，再抛出。
7. **收敛与导出**（L71-73）：`Shutdown()` 等待后端线程结束；只要存在 OK 帧就导出 `CameraTrajectory.txt` 与 `KeyFrameTrajectory.txt`。
8. **时序统计**（L74-82）：排序后写 `tracking_timing.yaml`（帧数、均值、中位数、各状态计数、预览是否人工停止）；若无 OK 帧则退出码 2。

### 3.5 配置解析（C++ 三个读取者）

| 读取者 | 解析范围 | 关键行为 |
|---|---|---|
| [System.cc](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L70-L107) | `File.version`、`System.*`、`loopClosing` | `File.version == "1.0"` 时构造 `Settings`（新式解析）；否则走旧式 Atlas 字段 |
| [Settings.cc](file:///home/aaa/ORB-SLAM3_original0/src/Settings.cc) / [Tracking.cc newParameterLoader](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L716-L798) | 相机/畸变/深度因子/FPS/ORB 提取器 | 相机标定、`mbf/mThDepth`、`mDepthMapFactor=1/5000`、ORB 提取器参数 |
| [DynamicDetector.cc](file:///home/aaa/ORB-SLAM3_original0/src/Deep/DynamicDetector.cc#L184-L660) | YOLO/B1/B2/B3/B4/关联/特征策略/静态质量/两阶段 | 严格类型校验、跨模块约束校验、模式矩阵校验 |

`DynamicDetector` 的校验顺序值得注意：

1. `ValidateB2`（L53-92）：候选/关联/几何/三区阈值/AUC 参数。
2. `ValidateFrontend`（L93-146）：`DynamicFrontend.Mode` 与 `TwoStage.*`、`Yolo.Enable`、`MaskFeatureReject.Enable`、B2/B3/B4 的一致性矩阵。
3. 跨模块约束（L425-541）：可靠性增强要求 B2 三开关、Mode 3 要求精筛与 B4 非 EvidenceOnly、地图准入要求精筛、`UseContinuousQuality` 未实现必须为 0 等。
4. 静态质量（L458-472）：仅纯视觉 RGB-D 且完整 Mode 3 可用。

### 3.6 初始化（`System` 构造）

[System.cc L42-253](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L42-L253)：

1. 打开 `cv::FileStorage`，失败直接 `exit(-1)`。
2. `File.version="1.0"` → `new Settings(...)`，打印完整标定摘要；本配置走此路径。
3. 读取 `loopClosing=1` → 启用回环。
4. `System.LoadAtlasFromFile` 为空 → 从零创建：加载 ORB 词袋、`KeyFrameDatabase`、`Atlas(0)`。
5. 创建 `FrameDrawer`、`MapDrawer`。
6. **构造 `Tracking`**（L192-193）：相机/ORB 参数、`DynamicDetector`、各 CSV 流、`InstanceTrackManager`、`B3Fusion`、`B4TemporalStateMachine`、`B2MotionEvidence` 均在此初始化（见 [Tracking.cc L70-312](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L70-L312)）。
7. **地图准入与历史 Atlas 兼容检查**（L197-203）：若启用地图准入且 Atlas 含旧关键帧但无语义快照，直接抛异常，禁止静默降级。
8. 启动 `LocalMapping` 线程（L205-220）、`LoopClosing` 线程（L222-235），建立线程间指针。
9. `Viewer` 仅在 `bUseViewer=true` 时启动；本配置 `Run.Viewer=0`，因此无 Pangolin 窗口。
10. 设置静默日志级别（L251）。

`Run.Viewer=0`、`Run.Pace=1` 与 `ablation_sequence` 的 `argv[7]/argv[8]` 对应关系在入口层已闭合。

### 3.7 单帧执行链（`TrackRGBD` → `GrabImageRGBD` → `Track`）

#### 3.7.1 入口与预处理

[Tracking.cc L1757-1956](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L1757-L1956)：

1. **输入时序校验**：`InstanceTrackManager::ValidateInputTime`、`B4TemporalStateMachine::ValidateTimestamp`，时间倒退直接抛异常。
2. **帧级诊断状态复位**（L1763-1779）：两阶段完成标志、粗位姿上下文、关键帧决策上下文、静态质量帧号。
3. **YOLO 推理**（L1791）：`mpDynamicDetector->Detect(imRGB, mbRGB, timestamp)` → 返回 B1 掩膜（本配置 `MaskFeatureReject=0`，该掩膜不进入主特征提取），并把原始实例掩膜保存在 `LastRGBDInstances()`。
4. **B1 硬掩膜判定**（L1797-1800）：显式 Mode 3 下 `useB1FeatureMask=false`，`featureMask` 为空。
5. **灰度/深度转换**（L1801-1820）：RGB→灰度；深度乘 `mDepthMapFactor`（0.0002）转为米。
6. **实例身份关联**（L1822-1839）：`InstanceTrackManager::Associate(...)` 为同一帧实例分配唯一 `trackId`，并生成 `association` 证据；终止事件同时清理 B4 轨迹与 B2 历史；重复 `trackId` 直接抛异常。
7. **B2 候选特征通道**（L1841-1845）：`ExtractCandidates(...)` 使用独立候选 ORB 提取器，从实例安全内部提取特征，**不写入主 Frame 特征数组**。
8. **Frame 构造**（L1847-1850）：RGB-D Frame 以 `featureMask` 执行 ORB 提取；B1 关闭时 `person_main_orb` 仍可统计主特征落入人体掩膜的数量。
9. **语义标注**（L1856-1869）：`AnnotateRGBDFeatures` 将每个主特征划分为 `BACKGROUND / PERSON_INTERIOR / PERSON_BOUNDARY / UNKNOWN`，并写入实例/轨迹/上一帧 B4 状态；重叠实例不分配唯一身份。
10. **粗阶段策略快照**（L1872-1874）：基于“上一帧 B4 状态”冻结 `FeatureUsePolicy`，供后续一致性断言。
11. **证据包准备**（L1909-1914）：B2 候选帧、语义帧号、粗策略快照就位，置 `mbRGBDEvidenceReady=true`。
12. **进入 `Track()`**（L1916）。
13. **证据补跑**（L1924-1926）：若 `Track()` 因初始化/提前返回未处理证据，则在最终位姿上补跑一次；`UseCoarsePoseForB2=1` 时补跑使用 `bootstrap_or_unavailable` 来源。
14. **日志与诊断**（L1939-1940）：`UpdateDynamicLogs()` + `EmitFrontendDiagnostics()`（YOLO 日志、B3/B4 行、动态前端 CSV）。
15. **静态质量兜底行**（L1942-1953）：若启用但未产生精筛边，仍写一行 `FINAL_OPTIMIZATION_NOT_RUN`，保证帧覆盖。

#### 3.7.2 `Track()` 内部分支

[Tracking.cc L2992-3585](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2992-L3585)：

| 阶段 | 触发条件 | 行为 |
|---|---|---|
| 初始化 | `mState==NOT_INITIALIZED` | `StereoInitialization()`：以第一帧建图，`MapAdmissionBatch` 仅允许背景/静止目标建点 |
| 粗位姿 | `mState==OK` | `TrackReferenceKeyFrame()` 或 `TrackWithMotionModel()`；两条路径都汇入 `OptimizeNormalInitialPose` |
| 粗筛 | Mode 3 且 `CoarseFilter.Enable=1` | `OptimizeWithCoarseFeatureFilter`：按上一帧 B4 状态剔除 P/D/边界特征；失败则回退原优化并记录原因 |
| 粗质量 | `UseCoarsePoseForB2=1` | `FinalizeCoarsePoseQuality`：匹配数/内点/内点率/重投影中值 + 背景内点/覆盖率/重投影，决定 B2 是否可信 |
| B2/B3/B4 | 每帧恰好一次 | `RunRGBDGeometryEvidence`（含只读断言）→ `RunB3SemanticGeometryFusion` → `RunB4TemporalStateMachine` |
| 精筛 | `FinePolicy.Enable=1` | `ApplyFineFeaturePolicy("pre_local_map")` 与 `TrackLocalMap` 内 `"pre_pose_optimization"` 两次应用，按当前帧 B4 状态剔除 P/D/边界 |
| 精位姿 | `bOK` | `TrackLocalMap()`：`SearchLocalPoints` + `PoseOptimization`，静态质量加权可选 |
| 关键帧 | `NeedNewKeyFrame()` | `CurrentKeyFrameGate` 校验证据完整/精筛成功/位姿有限/策略对齐后才允许 `CreateNewKeyFrame()` |
| 地图准入 | `MapAdmission.Enable=1` | 建关键帧前 `PrepareFrameMapAdmission`，建点前 `admission.Check(i)`，拒绝 P/D/边界/未知 |

关键点：

- **证据只读不干预**：`RunRGBDGeometryEvidence` 在 B2 前快照 `mvpMapPoints/mvbOutlier/N/descriptors/pose`，B3/B4 后逐项比较，任何变化都抛异常（[L2403-2413](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2403-L2413)）。
- **粗/精位姿同源**：B2 显式拒绝混合粗位姿与精位姿历史（[B2MotionEvidence.cc L574-576](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc#L574-L576)）；`ProcessInput` 使用 `current.Tcw * previous.Tcw.inverse()` 作为相对位姿，避免重新估计。
- **精筛失败不恢复 P/D**：`TrackLocalMap` 中静态支持不足直接返回 false，走原有丢失/重定位路径（[L4245-4251](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4245-L4251)）。
- **关键帧门控**：`NeedNewKeyFrame` 只使用精筛后的 `finalInliers`，绝不以粗阶段内点替代（[L4483-4488](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4483-L4488)）。

#### 3.7.3 B2：几何运动证据

[B2MotionEvidence.cc L570-693](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc#L570-L693)：

1. **帧级门控**：位姿来源一致、位姿对可信、帧号连续、时间戳递增。
2. **实例关联**：仅当 `allowGeometryPair`、状态继承允许、`CONTINUOUS_CONFIRMED`、实例/轨迹 ID 一致时才建立 B2 前后帧配对。
3. **几何残差**：描述子互匹配 + Lowe 比例 + 深度有效性/深度边缘/边界距离过滤；用显式相对位姿重投影得到 `r3D`，并以背景参考归一化。
4. **三区判定**：`rawMoving/normMoving/highRatioMoving` 与 `rawStatic/normStatic/highRatioStatic` 双门限，输出 `MOVING_CANDIDATE / STATIC_CANDIDATE / UNCERTAIN / UNRELIABLE`。
5. **AUC（未提交新能力，当前关闭）**：`B2.Geometry.AUC.Enable=0` 且 `Decision.Method=background_mad` 时不进入计算；开启后为影子采集，只有 `Method=depth_matched_auc` 才替换主判定（[L1108-1135](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc#L1108-L1135)）。
6. **CSV**：`b2_instance_evidence.csv`（逐实例）与可选 `b2_candidate_features.csv` / `b2_background_residuals.csv`。

#### 3.7.4 B3：语义–几何融合

[Tracking.cc L2467-2516](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2467-L2516) + [B3SemanticGeometryFusion.cc]

- 以 `instance_id` 为同帧连接键，`track_id` 为持久连接键；YOLO 与 B2 的 `track_id/class_id` 不一致直接抛异常。
- 输出 `B3_FUSION_UNRELIABLE / SEM_DYNAMIC_GEOM_MOVING / SEM_DYNAMIC_GEOM_STATIC / SEM_NONPERSON_*`，并给出 `recommended_action/applied_action`。
- 当前 `B3.EvidenceOnly=1`，`applied_action` 固定为 `NONE_EVIDENCE_ONLY`，不修改帧或地图。

#### 3.7.5 B4：时序状态机

[Tracking.cc L2518-2530](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2518-L2530) + [B4TemporalStateMachine.cc L39-113](file:///home/aaa/ORB-SLAM3_original0/src/B4TemporalStateMachine.cc#L39-L113)：

- 只有“可靠的人体语义 + 可靠几何”证据才能推动状态：
  - `PENDING --(连续 3 帧运动)--> DYNAMIC`
  - `PENDING --(连续 6 帧静止)--> STATIC`
  - `STATIC --(1 帧运动)--> PENDING`
  - `DYNAMIC --(连续 10 帧静止)--> PENDING`（不允许直接回 STATIC）
- `UNRELIABLE` 是“冻结”而非“反证”，不重置任何可靠计数。
- 证据有效期：帧间隔 > 0.20 s 或静止状态年龄 > 0.30 s 时清理计数/状态，日志记录 `expiry_reason`。
- 轨迹 TTL=15 帧；丢失但未超时的轨迹仍以灰色显示，不参与动作。

#### 3.7.6 特征使用策略与精筛

[FeaturePolicyEvaluator.cc L28-99](file:///home/aaa/ORB-SLAM3_original0/src/FeaturePolicyEvaluator.cc#L28-L99)：

| 语义区域 | 粗阶段（上一帧状态） | 精阶段（当前帧状态） | 地图阶段 |
|---|---|---|---|
| BACKGROUND | USE_NORMAL | USE_NORMAL | USE_NORMAL |
| PERSON_INTERIOR + S | USE_NORMAL | USE_NORMAL | USE_NORMAL |
| PERSON_INTERIOR + P | EXCLUDE_PENDING | EXCLUDE_PENDING | EXCLUDE_PENDING |
| PERSON_INTERIOR + D | EXCLUDE_DYNAMIC | EXCLUDE_DYNAMIC | EXCLUDE_DYNAMIC |
| PERSON_BOUNDARY | EXCLUDE_BOUNDARY | EXCLUDE_BOUNDARY | EXCLUDE_BOUNDARY |
| UNKNOWN | EXCLUDE_UNKNOWN | EXCLUDE_UNKNOWN | EXCLUDE_UNKNOWN |

[FineFeaturePolicy.cc L17-58](file:///home/aaa/ORB-SLAM3_original0/src/FineFeaturePolicy.cc#L17-L58) 在每次应用后执行不变量检查：被拒特征必须已从 `mvpMapPoints` 移除、`mvDynamicExcluded` 与策略一致、优化器输入中不得残留 P/D/边界特征。

#### 3.7.7 关键帧与地图准入

[Tracking.cc L4643-4730](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4643-L4730)：

1. `create_guard` 记录并校验门控；精筛未执行或失败则不建关键帧。
2. `PrepareFrameMapAdmission` 冻结 `MAPPING` 阶段策略到 Frame。
3. `KeyFrame` 构造时复制语义快照；`MapAdmissionBatch::Check/ Created` 对每个候选点校验，并写出 `map_admission_*.csv`。
4. 若快照未对齐或策略被篡改，`AllowsMapCreation` 抛异常而非静默放行（[MapAdmission.cc L36-47](file:///home/aaa/ORB-SLAM3_original0/src/MapAdmission.cc#L36-L47)）。

#### 3.7.8 每帧日志与诊断

- `UpdateDynamicLogs`（[L2532-2706](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2532-L2706)）：打印 `[B3]`/`[B4]`，写 B3/B4 汇总 CSV。
- `EmitFrontendDiagnostics`（[L2708-2762](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2708-L2762)）：打印 `[FRONTEND]`，刷新 FrameDrawer，按需保存 overlay。
- `CollectDynamicDiagnostics`（[TrackingDiagnostics.cc L47-248](file:///home/aaa/ORB-SLAM3_original0/src/TrackingDiagnostics.cc#L47-L248)）：生成 `FRAME/INSTANCE/FEATURE_GROUP` 三类行，写入 `dynamic_frontend_online.csv`；Shutdown 时 `Finalize` 汇总为 `dynamic_frontend.csv` 并关联地图准入事件。

### 3.8 后端线程

- `LocalMapping`：关键帧进入后执行地图点剔除/创建、局部 BA、关键帧剔除；`mnMatchesInliers` 由前端共享，用于跟踪质量约束。
- `LoopClosing`：`loopClosing=1` 时执行回环检测、Sim3 校正、全局 BA；会触发追踪端的位姿更新。
- `Viewer`：本次关闭。
- 审计约束：启用地图准入时，`System` 拒绝加载缺少语义快照的旧 Atlas（[System.cc L197-203](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L197-L203)）。

### 3.9 关闭与输出

[System.cc L526-569](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L526-L569)：

1. `LocalMapping`/`LoopClosing` 请求结束并等待（含 GBA）；Viewer 非调用线程时 join。
2. `DynamicDetector::WriteSummary("semantic_timing.yaml")`：YOLO 开关、类别、掩膜拒绝、B2 开关、推理次数/总耗时。
3. `SaveMapAdmissionAudit(...)`：写 `map_admission_final_audit.csv`（关键帧数、特征槽位、正/反向观测、违规观测、未对齐关键帧）。
4. `FinalizeDynamicDiagnostics()`：把在线诊断汇总为最终 CSV。
5. 可选保存 Atlas（本配置为空，不保存）。
6. `ablation_sequence` 随后调用 `SaveTrajectoryTUM` / `SaveKeyFrameTrajectoryTUM`：
   - 帧轨迹：按 `mlRelativeFramePoses` + 参考关键帧位姿恢复，跳过丢失帧，第一关键帧为原点；
   - 关键帧轨迹：按关键帧 ID 排序，跳过坏帧。

---

## 4. 配置解析明细

### 4.1 `Run.*` 运行键（Python 层）

| 键 | 当前值 | 类型 | 作用 |
|---|---|---|---|
| `Run.Mode` | `"rgbd"` | str | 传感器模式，传给 `ablation_sequence argv[1]` |
| `Run.BuildDir` | `"build_static_quality"` | str | 解析 exe 与 `.so` |
| `Run.Sequence` | TUM fr3_walking_rpy | str | 图像根目录 |
| `Run.Associations` | 866 行关联文件 | str | RGB/深度配对 |
| `Run.OutputRoot` | `results/unified` | str | 运行目录父路径（被 `.gitignore` 忽略） |
| `Run.MaxFrames` | `0` | int | 0 表示完整序列 |
| `Run.Viewer` | `0` | int | 不启动 Pangolin |
| `Run.Pace` | `1` | int | 按数据时间戳节流 |
| `Run.TimeoutSeconds` | `3600` | int | 子进程硬超时 |

### 4.2 算法键分组（C++ 层）

| 组 | 键数 | 主要解析/校验点 |
|---|---:|---|
| `File` / `Camera*` / `Stereo` / `RGBD` / `ORBextractor` / `loopClosing` / `System` | 25 | `Settings`、`Tracking::newParameterLoader` |
| `Yolo` / `MaskPostProcess` / `MaskFeatureReject` / `Semantic` | 20 | `DynamicDetector` 构造、`ValidateFrontend` |
| `InstanceAssociation` | 28 | `ValidateInstanceAssociation` |
| `FeaturePolicy` / `FeatureSemantic` | 11 | 特征策略/语义标注校验 |
| `B2` | 66 | `ValidateB2` + AUC 完整性校验 |
| `B3` / `B4` | 27 | 融合配置、证据有效期校验 |
| `StaticQuality` | 5 | 仅完整 Mode 3 RGB-D |
| `TwoStage` / `DynamicFrontend` | 12 | 模式矩阵 |
| `Viewer` / `Experiment` | 11 | Viewer 参数、帧时序日志 |

### 4.3 Mode 3 约束与实测

| 约束 | 配置值 | 结果 |
|---|---|---|
| `TwoStage.Enable=1` | 1 | 通过 |
| `Yolo.Enable=1` | 1 | 通过 |
| `MaskFeatureReject.Enable=0` | 0 | 通过 |
| `B2/B3/B4.Enable=1` | 1/1/1 | 通过 |
| `B2.EvidenceOnly=1`、`B3.EvidenceOnly=1` | 1/1 | 通过 |
| `B4.EvidenceOnly=0` ⇔ `FinePolicy.Enable=1` | 0 / 1 | 通过 |
| `CoarseFilter/UseCoarsePoseForB2/Fallback=1` | 1/1/1 | 通过 |
| `FeatureSemantic.Enable=1`、`FeaturePolicy.Enable=1`、`EvidenceOnly=0` | 1/1/0 | 通过 |
| `MapAdmission.Enable=1` 要求 `FinePolicy.Enable=1` | 1 / 1 | 通过 |
| `B4.Pending.UseForPose=0`、保留建图开关=0 | 0/0/0 | 通过 |
| `B2.Reliability.Enable=1` 要求 B2 三开关 + 粗位姿 | 1 + 全开 | 通过 |
| `UseContinuousQuality=0` | 0 | 通过 |
| `StaticQuality.Enable=0` | 0 | 通过（若为 1 还需完整 Mode 3） |

> 运行时日志第 53 行确认 `mode=TWO_STAGE_ACTION`，说明上述矩阵全部通过。

### 4.4 AUC 新增键与开关关系

| 键 | 当前值 | 说明 |
|---|---|---|
| `B2.Geometry.Decision.Method` | `"background_mad"` | 主判定仍为旧方法 |
| `B2.Geometry.AUC.Enable` | `0` | 关闭影子采集 |
| `B2.Geometry.AUC.MaxDepthDifferenceMeters` | `0.10` | 深度邻域带宽（米） |
| `B2.Geometry.AUC.MinLocalBackground` | `10` | 每个实例点所需邻域背景数 |
| `B2.Geometry.AUC.MinCoverage` | `0.90` | 覆盖率下限 |
| `B2.Geometry.AUC.MinEffectiveBackground` | `10` | 有效背景样本量下限（ESS） |
| `B2.Geometry.AUC.Static/MovingThreshold`、`Static/MovingDeltaMeters` | 注释留空 | 只有四项同时存在且满足 `static < moving` 才允许 `depth_matched_auc` |

代码行为（未提交部分）：

- `DynamicDetector` 在 `Method=depth_matched_auc` 但四阈值不全时**启动即抛异常**；
- `B2MotionEvidence` 构造时再次校验，防止绕过 YAML；
- 影子模式下 `auc_geometry_state` 记录但不参与 `geometry_state`，B3/B4 仍由旧判定驱动；
- CSV 仅在 AUC 开启时追加 AUC 列；当前配置的输出 schema 与旧版完全一致。

---

## 5. 输出链路与产物映射

### 5.1 开关 → 产物 → 写入点

| 配置开关 | 产物 | 写入点 |
|---|---|---|
| 存在 OK 帧时 | `CameraTrajectory.txt`、`KeyFrameTrajectory.txt` | `ablation_sequence` L71-73 → `System::SaveTrajectoryTUM` |
| `Experiment.FrameLog=1` | `frame_timing.csv` | `ablation_sequence` L39-40/L59 |
| 始终 | `tracking_timing.yaml` | `ablation_sequence` L76-80 |
| 始终 | `semantic_timing.yaml` | `System::Shutdown` → `DynamicDetector::WriteSummary` |
| `DynamicFrontend.Debug.SaveCsv=1` | `dynamic_frontend_online.csv`、`dynamic_frontend.csv`、`dynamic_frontend_schema.json` | `FrontendDiagnosticLog` + `Finalize` |
| `InstanceAssociation.Debug.SaveCsv=1` | `instance_association_<stamp>.csv` | `Tracking` 构造 + `LogInstanceAssociations` |
| `TwoStage.UseCoarsePoseForB2=1` | `coarse_pose_quality_<stamp>.csv` | `FinalizeCoarsePoseQuality` |
| `TwoStage.CoarseFilter.Enable=1` | `coarse_feature_filter_<stamp>.csv` | `OptimizeNormalInitialPose` |
| `TwoStage.FinePolicy.Enable=1` | `fine_feature_policy_<stamp>.csv`、`keyframe_stage_<stamp>.csv` | `ReportFineFeaturePolicy`、`RecordKeyFrameStage` |
| `TwoStage.MapAdmission.Enable=1` | `map_admission_<stamp>.csv`、`map_admission_final_audit.csv` | `MapAdmissionBatch`、`SaveMapAdmissionAudit` |
| `FeaturePolicy.SaveSummaryCsv=1` | `feature_policy_summary_<stamp>.csv` | `WriteFeaturePolicyCsv` |
| `B3.Debug.SaveSummaryCsv=1` | `b3_fusion_summary_<stamp>.csv` | `UpdateDynamicLogs` |
| `B4.Debug.SaveSummaryCsv=1` | `b4_state_summary_<stamp>.csv` | `UpdateDynamicLogs` |
| `B2.Debug.SaveCsv=1` + `SaveSummaryCsv=1` | `b2_evidence_*/b2_instance_evidence.csv`、`b2_metadata.txt` | `B2MotionEvidence` |
| `B2.Debug.SaveFeatureCsv=1` | `b2_candidate_features.csv` | `B2MotionEvidence` |
| `B2.Geometry.AUC.Enable=1` + `SaveFeatureCsv=1` | `b2_background_residuals.csv` | `B2MotionEvidence` |
| `StaticQuality.Enable=1` + `SaveSummaryCsv=1` | `static_quality_<stamp>.csv` | `Tracking` 构造 |
| `Yolo.SaveMask/SaveOverlay=1` | `masks_<id>/index.csv` + PNG | `DynamicDetector::InferOne` |

### 5.2 本次完整运行（`results/unified/unified_rgbd_20261121_045320_458665`）

| 指标 | 数值 |
|---|---|
| 运行时间 | 194.02 s |
| 处理帧数 | 866（0–865） |
| 跟踪状态 | OK=808，RECENTLY_LOST=58，LOST=0 |
| 单帧耗时 | 均值 203.2 ms，中位数 199.4 ms |
| YOLO | 866 次推理，累计 144.77 s |
| 帧轨迹 | 866 行，首末时间戳与 `frame_timing.csv` 一致 |
| 关键帧轨迹 | 176 行 |
| B2 证据 | 965 个实例行，覆盖 642 帧；`UNRELIABLE=871`、`STATIC_CANDIDATE=77`、`UNCERTAIN=17` |
| B3 融合 | 965 行；`FUSION_UNRELIABLE=888`、`SEM_DYNAMIC_GEOM_STATIC=77` |
| B4 状态 | 1977 行，覆盖 780 帧；`P=1889`、`S=88` |
| 地图准入 | 9403 条事件；最终审计 `forbidden_observations=0`、`unaligned_keyframes=0` |
| 缺失产物 | `b2_candidate_features.csv`（开关 0）、`b2_background_residuals.csv`（AUC 0）、`masks_*`（开关 0）、`static_quality_*.csv`（关闭）——均与配置一致 |

---

## 6. 一致性校验结果

### 6.1 配置键覆盖

- 配置文件共 **214** 个唯一键、**0** 个重复键。
- 对 `src/`、`include/`、`tools/*.cc`、`tools/*.py` 做全量字符串检索：**214/214** 个键均有读取点，**0 个悬空键**。
- 反向检查：源码读取但 YAML 未写的键共 8 个：

| 键 | 性质 | 结论 |
|---|---|---|
| `B2.Geometry.AUC.StaticThreshold/MovingThreshold/StaticDeltaMeters/MovingDeltaMeters` | 可选定标阈值 | 配置中按注释留空；`Method=background_mad` 时不要求，符合设计 |
| `B2.Geometry.MinValidFeaturesPerInstance` | 旧键迁移路径 | 当前使用新键 `MinValidFeatures`，且代码禁止两者并存 |
| `B2.Geometry.MinValidRatio` | 旧键迁移路径 | 当前使用新键 `MinValidMatchRatio` |
| `Yolo.DilateRadius` | 旧键迁移路径 | 当前使用 `MaskPostProcess.*`，代码禁止并存 |
| `StaticQuality.h` | 字符串检索误报（头文件名） | 非配置键 |

### 6.2 配置内部一致性

- 三区阈值满足 `RawStatic(0.018) < RawMoving(0.020)`、`NormStatic(0.10) < NormMoving(0.40)`、`HighRatioStatic(0.06) < HighRatioMoving(0.10)`。
- 粗阶段阈值 `MinCoarseInliers=30` / `MinCoarseInlierRatio=0.30` 与 B2 可靠性背景门限一致。
- `Semantic.SelectedClassNames=["person"]` 与 `Yolo.DynamicClasses=[0]` 数量/语义一致。
- `Yolo.NumClasses=80` 与模型输出类别数一致（`YOLOSeg` 构造时校验）。
- `B4.EvidenceExpiry.MaxGapSeconds=0.20` 大于 30 FPS 的帧间隔，正常连续帧不会误过期。
- 配置头注释存在两处与取值不符（见 §6.7-F1），但不影响解析。

### 6.3 代码–配置–构建一致性

| 检查 | 证据 | 结论 |
|---|---|---|
| AUC 新代码是否编入 `.so` | `strings libORB_SLAM3.so` 命中 `depth_matched_auc`、`AUC_NOT_CALIBRATED`、`b2_background_residuals.csv` | 一致 |
| 构建目录指向当前源码 | `CMakeCache.txt: CMAKE_HOME_DIRECTORY=/home/aaa/ORB-SLAM3_original0` | 一致 |
| 运行时库解析 | `ldd` 指向 `build_static_quality/lib` 与本地 `third_party_ort` | 一致 |
| 可执行文件哈希 | `801abe72…` 与运行清单一致 | 一致 |
| 源文件与构建时序 | 最新内容变更源 11-09，`.so` 11-17 | 一致 |
| 头文件依赖 | `B2MotionEvidence.h` 通过 `Deep/DynamicDetector.h` 间接获得 `DepthMatchedAucResult` | 可编译，但为间接依赖（F9） |
| 新测试目标 | `CMakeLists.txt` 新增 `depth_matched_auc_test`，二进制已存在 | 一致 |

### 6.4 运行一致性

| 检查 | 结果 |
|---|---|
| `--dry-run` 生成的 9 参数命令 | 与 `ablation_sequence` 的 `argc==9` 约定一致 |
| 30 帧探针（当前工作区） | `exit_code=0`，`OK=30`，轨迹 30 / 关键帧 7 |
| 866 帧完整运行 | `exit_code=0`，`validation_status=0` |
| `frame_timing.csv` 与 `tracking_timing.yaml` | 866 行；状态计数 808/58/0 完全一致 |
| 帧轨迹行数与帧数 | 866 = 866 |
| `[RUN]` 汇总与 CSV | `OK=808 RECENTLY_LOST=58 LOST=0` 与 CSV 统计一致 |
| 关键帧轨迹与地图准入审计 | 176 行 = 176 个关键帧 |
| 日志错误扫描 | 0 条 `ERROR`/`WARNING`，0 次配置迁移告警 |
| 证据只读断言 | 每帧 `[B2 READONLY] … unchanged=1` 均通过 |

### 6.5 输出 Schema 一致性

- `b2_instance_evidence.csv` 表头 37 列，与 `WriteCsv` 在 AUC 关闭时的写入列数完全一致（逐行逗号数校验通过）。
- `b2_metadata.txt` 的 YAML/模型 SHA-256 与运行清单一致；`git_commit=0576169…` 与 HEAD 一致。
- `analyze_b2_motion_evidence.py` 同时兼容旧列名（`bg_count` 等）与当前列名（`background_sample_count` 等），离线分析不需要改脚本。
- `audit_b2_reliability_logs.py` 依赖的 `reliability_enabled` 列存在。
- `calibrate_b2_auc.py` 依赖的 `auc_3d`、`delta_3d_m`、`evidence_sufficient`、`auc_reference_reliable`、`auc_geometry_state` 列仅在 `AUC.Enable=1` 时出现；当前配置不产生这些列，定标前需显式开启影子采集（与配置注释一致）。

### 6.6 单元测试

| 测试 | 结果 |
|---|---|
| `build_static_quality/bin/depth_matched_auc_test` | PASS：深度匹配、平局、带符号幅度、覆盖率、背景复用、ESS、数值边界 |
| `build_static_quality/bin/b2_reliability_test` | PASS：深度边缘/空洞/匹配不足/身份历史、AUC 路由与影子、CSV 列对齐、YAML 校验、B4 冻结与过期 |
| `python3 tools/test_calibrate_b2_auc.py` | 4 项测试全部通过，并生成示例阈值 |

### 6.7 发现清单

| 编号 | 级别 | 发现 | 证据 | 建议 |
|---|---|---|---|---|
| F1 | 低 | 配置头注释与实际取值不符：注释称“多类别”“B2 可靠性增强关闭”，实际 `Semantic.MultiClass.Enable=0`、`B2.Reliability.Enable=1` | [unified_rgbd.yaml L5-L6](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml#L5-L6)、[L99](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml#L99)、[L200](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml#L200) | 更新注释，避免误读实验预设 |
| F2 | 低 | Mode 3 启动日志固定打印 `map admission disabled`，但实际已启用并产生 9403 条准入事件 | [DynamicDetector.cc L517-L520](file:///home/aaa/ORB-SLAM3_original0/src/Deep/DynamicDetector.cc#L517-L520)、`run.log:53` | 改为按 `mapAdmissionEnable` 输出 |
| F3 | 低 | 四个新构建目录未被 `.gitignore` 覆盖（`!*/` 规则使其全部可见） | [.gitignore L1-L8](file:///home/aaa/ORB-SLAM3_original0/.gitignore#L1-L8) | 增加 `build_*/` 或显式忽略 |
| F4 | 低 | 运行清单记录 exe 哈希但未记录 `libORB_SLAM3.so` 哈希；`b2_metadata` 的 `git_commit` 不反映未提交改动 | [run_ablation.py L79-L89](file:///home/aaa/ORB-SLAM3_original0/tools/run_ablation.py#L79-L89) | 在清单中补 `.so` 与 ONNX Runtime 版本/哈希 |
| F5 | 低 | `run_config.py` 预检未检查 `Yolo.ModelPath` 是否存在；缺失时只能等到 C++ 构造 YOLO 才失败 | [run_config.py L63-L71](file:///home/aaa/ORB-SLAM3_original0/tools/run_config.py#L63-L71) | 预检时读取 `Yolo.ModelPath` 并校验 |
| F6 | 信息 | Mode 3 下 `person_mask_ratio=0.0000` 属预期：该指标统计的是 B1 硬掩膜，而 `MaskFeatureReject=0` 时掩膜为空 | [Tracking.cc L1797-L1800](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L1797-L1800)、[L2720-L2726](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2720-L2726) | 如需人体像素占比，应使用实例掩膜或 `person_main_orb` |
| F7 | 信息 | 当前配置无法直接运行 AUC 定标脚本（AUC 关闭且 `SaveFeatureCsv=0`，输出无 AUC 列） | [unified_rgbd.yaml L212-L221](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml#L212-L221) | 定标前按 README 开启 `AUC.Enable=1` 与 `SaveFeatureCsv=1` |
| F8 | 信息 | `StaticQuality.SaveSummaryCsv=1` 在 `StaticQuality.Enable=0` 时不产生文件，属无效组合 | [unified_rgbd.yaml L259-L263](file:///home/aaa/ORB-SLAM3_original0/configs/unified_rgbd.yaml#L259-L263) | 可保持，或与关闭状态同步 |
| F9 | 信息 | `B2MotionEvidence.h` 使用 `DepthMatchedAucResult` 但未直接包含 `DepthMatchedAuc.h`，依赖 `Deep/DynamicDetector.h` 的传递包含 | [B2MotionEvidence.h L11](file:///home/aaa/ORB-SLAM3_original0/include/B2MotionEvidence.h#L11)、[DynamicDetector.h L9](file:///home/aaa/ORB-SLAM3_original0/include/Deep/DynamicDetector.h#L9) | 建议直接包含，降低头文件重构风险 |

---

## 7. 复现与验收

### 7.1 标准入口

```bash
cd /home/aaa/ORB-SLAM3_original0
python3 tools/run_config.py configs/unified_rgbd.yaml --dry-run
python3 tools/run_config.py configs/unified_rgbd.yaml
```

### 7.2 快速探针（不修改仓库内配置）

```bash
# 复制配置到 /tmp，改 MaxFrames/OutputRoot/Pace/Timeout
python3 tools/run_config.py /tmp/unified_rgbd_probe.yaml
```

### 7.3 验收断言

1. `results/unified/<run>/exit_code.txt` 为 `0`。
2. `trajectory_line_count.txt` 两行均非 0，且 `CameraTrajectory.txt` 行数等于 `frame_timing.csv` 行数。
3. `run_manifest.json` 中 `config_sha256`、`executable_sha256` 与当前文件一致。
4. `run.log` 无 `ERROR`/`WARNING`，末行 `[RUN]` 状态计数与 `frame_timing.csv` 吻合。
5. `map_admission_final_audit.csv` 的 `forbidden_observations=0`、`unaligned_keyframes=0`。
6. 期望缺失的产物（本配置下 `b2_candidate_features.csv`、`b2_background_residuals.csv`、`masks_*`、`static_quality_*.csv`）确实不存在。

---

## 8. 附录：关键代码位置

| 主题 | 文件与行 |
|---|---|
| 配置预检与启动 | [run_config.py L14-L88](file:///home/aaa/ORB-SLAM3_original0/tools/run_config.py#L14-L88) |
| 运行隔离/清单/日志 | [run_ablation.py L39-L146](file:///home/aaa/ORB-SLAM3_original0/tools/run_ablation.py#L39-L146) |
| C++ 输入循环 | [ablation_sequence.cc L14-L84](file:///home/aaa/ORB-SLAM3_original0/tools/ablation_sequence.cc#L14-L84) |
| 系统初始化 | [System.cc L42-L253](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L42-L253) |
| RGB-D 跟踪入口 | [System.cc L339-L408](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L339-L408) |
| 单帧动态前端 | [Tracking.cc L1757-L1956](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L1757-L1956) |
| 跟踪主状态机 | [Tracking.cc L2992-L3585](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2992-L3585) |
| 粗筛/粗质量 | [Tracking.cc L2011-L2219](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2011-L2219) |
| B2/B3/B4 编排 | [Tracking.cc L2221-L2530](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L2221-L2530) |
| 精筛与 TrackLocalMap | [Tracking.cc L4224-L4360](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4224-L4360) |
| 关键帧门控/地图准入 | [Tracking.cc L4395-L4489](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4395-L4489)、[L4643-L4730](file:///home/aaa/ORB-SLAM3_original0/src/Tracking.cc#L4643-L4730) |
| 配置解析与校验 | [DynamicDetector.cc L53-L146](file:///home/aaa/ORB-SLAM3_original0/src/Deep/DynamicDetector.cc#L53-L146)、[L184-L660](file:///home/aaa/ORB-SLAM3_original0/src/Deep/DynamicDetector.cc#L184-L660) |
| B2 证据处理 | [B2MotionEvidence.cc L570-L693](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc#L570-L693)、[L907-L1135](file:///home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc#L907-L1135) |
| AUC 算法 | [DepthMatchedAuc.h L11-L99](file:///home/aaa/ORB-SLAM3_original0/include/DepthMatchedAuc.h#L11-L99) |
| B4 状态机 | [B4TemporalStateMachine.cc L39-L113](file:///home/aaa/ORB-SLAM3_original0/src/B4TemporalStateMachine.cc#L39-L113) |
| 特征策略 | [FeaturePolicyEvaluator.cc L28-L99](file:///home/aaa/ORB-SLAM3_original0/src/FeaturePolicyEvaluator.cc#L28-L99) |
| 精筛执行 | [FineFeaturePolicy.cc L17-L73](file:///home/aaa/ORB-SLAM3_original0/src/FineFeaturePolicy.cc#L17-L73) |
| 地图准入 | [MapAdmission.cc L14-L80](file:///home/aaa/ORB-SLAM3_original0/src/MapAdmission.cc#L14-L80) |
| 语义标注 | [FrameSemanticAnnotator.cc L43-L95](file:///home/aaa/ORB-SLAM3_original0/src/FrameSemanticAnnotator.cc#L43-L95) |
| 诊断日志 | [TrackingDiagnostics.cc L47-L253](file:///home/aaa/ORB-SLAM3_original0/src/TrackingDiagnostics.cc#L47-L253)、[FrontendDiagnosticLog.cc L41-L90](file:///home/aaa/ORB-SLAM3_original0/src/FrontendDiagnosticLog.cc#L41-L90) |
| 关闭与轨迹导出 | [System.cc L526-L671](file:///home/aaa/ORB-SLAM3_original0/src/System.cc#L526-L671) |
