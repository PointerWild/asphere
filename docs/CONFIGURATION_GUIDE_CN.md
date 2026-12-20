# 调整与复核 CFG03

## 日常操作

第一次构建和 CLion 设置见 [快速开始](../QUICK_START_CN.md)。在项目根编辑 config/customer.ini，保存后运行 project_code_a，参数填 --all --assume-mm-for-simulation。读入的是单份完整 INI。检查模式用 --validate-config，显示最终值用 --show-config。仅检查配置时不会求完整路径。--all 和 --generate 执行运动生成、验证和受控发布。--geometry 单独输出轮廓。按需在项目根执行以下命令。

    ./build/project_code_a --show-config
    ./build/project_code_a --all --assume-mm-for-simulation
    python3 -B python/check_cfg03.py outputs

复验时把下面的 RUN_ID 换成实际编号。使用对应的生效参数，尤其是当初有 CLI 进给覆盖时。Python 入口检查 XZB。复验旧 XZBC 使用 python/independent_r02.py 在历史副本上完成，避免脚本写报告到原记录。

    ./build/project_code_a --verify --run-dir outputs/history/run-RUN_ID --config outputs/history/run-RUN_ID/Effective_Config.ini --assume-mm-for-simulation
    python3 -B python/independent_cfg02.py outputs/history/run-RUN_ID

## 一次只改一个量

下列三个命令组各自从交付默认值建立一份临时完整配置，独立生成到临时目录。请从工程根在同一终端执行。临时目录保留结果。若已改过默认值，可改用 tests/fixtures/C.ini 作为原始输入。

    exe="$PWD/build/project_code_a"
    trial="$(mktemp -d)"
    echo "$trial"
    sed 's/^vertex_to_B_axis_center_distance=.*/vertex_to_B_axis_center_distance=84.899/' config/customer.ini > "$trial/L.ini"
    (cd "$trial" && "$exe" --all --config L.ini --assume-mm-for-simulation)

对照第 2 行和 Machine_Axis_Trajectory.csv 的 X_relative_mm、Z_relative_mm。默认起点 X 约 −67.20794，改为 84.899 后约 −75.27669。B 不变。虚拟示例不使用此距离。

    sed 's/^virtual_feed_mm_s=.*/virtual_feed_mm_s=0.12/' config/customer.ini > "$trial/feed.ini"
    (cd "$trial" && "$exe" --all --config feed.ini --assume-mm-for-simulation)

对照 Derived_Parameters.csv 的 requested_feed、feasible_feed_limit、peak_feed、actual_acceleration 和 duration。进给是有符号子午坐标的请求速度，F 是段的 XZ 弦长名义速度。受限或短行程时三种进给值可能不同。--virtual-feed-mm-s 显式覆盖文件内合法进给，覆盖有记录。日常请移除它。

    sed 's/^sample_period_s=.*/sample_period_s=0.0004/' config/customer.ini > "$trial/period.ini"
    (cd "$trial" && "$exe" --all --config period.ini --assume-mm-for-simulation)

检查 requested_sample_period、actual_sample_period、segment_count、node_count、Precision_Summary.csv。预计 207750 段。周期过小会触发资源保护，过大会触发中点或动态门禁。XZB 最多 250000 段，一般硬上限 2000000，INI 只能进一步收紧。geometry_sample_count 只控制轮廓输出。constraint_check_count 控制约束扫描。有限检查不能证明连续区间可行。新工况均须复验。

## 模型、方言、历史

|任务|完整输入|限制|
|---|---|---|
|实测标量点目标|config/customer.ini|参数化 B 工件支链，XZB，L=75.227|
|原点目标|config/examples/b_axis.ini|同一假设，L=84.899|
|原虚拟全径|config/examples/virtual.ini|LEGACY_VIRTUAL，两个假设均为 NONE，私有逆时间 XZBC|
|球冠研究|config/examples/tool_cap.ini|参数化 B 与显式弦径球冠，示例为 Ø4，不能照搬到 Ø8.3|
|冻结测试|config/legacy 和 tests/fixtures|保留旧证据和压力工况。reject.ini 用于 Ø19 拒绝测试|
|机械证据|config/evidence|可追溯，未自动合并或启用|

显式 --config 只选指定文件。缺失的已知旧相对路径按映射警告后迁移，存在的旧文件优先。任意错误路径不回退。原样保存的 examples 及 legacy 可能含旧说明。配置冲突时参照当前指南和 [逐键表](PARAMETER_REFERENCE.md)。新建实验可把所选样例复制到别处，使用 --config 选择。切回日常时移除 --config。参数化 B 必须全径、XZB 和显式拓扑。XZB 本身不启用 B 偏置。球冠必须先启用参数化 B。点目标没有已标定的实体工具中心。C 及工具相位只在 XZB 外的诊断表中记录。虚拟半径用虚拟模板、LEGACY_HALF_DIAMETER 和 machining_diameter=0，保留 .cn。更早的非统一入口保持历史直接写文件的行为，务必在单独空目录运行，例如从工程根执行

    root="$PWD"
    old="$(mktemp -d)"
    (cd "$old" && "$root/build/project_code_a" --all --config "$root/config/legacy/customer_part_a.ini" --virtual-feed-mm-s 0.1 --assume-mm-for-simulation)

## 发布与追踪

默认取 outputs/latest/machining.nc，历史取控制台 RUN_DIRECTORY。Input_Config.ini 保存原文字节，Effective_Config.ini 保存生效值及 C 速度一致性字段，Derived_Parameters.csv 记录实际运行量，Run_Manifest.json 连接摘要和运行 ID。长期存档用 history，禁止在其中编辑。自定义输出根用 outputs_NAME，仅限单层。不得在该根内存放用户输入配置。旧 outputs/run-* 不会被清理。若分两次打开多个文件，请在读取前后核对清单 ID，避免跨两次运行读取。

失败先查控制台、Last_Attempt.json、运行 ID 和哈希。失败不会清空旧 latest。并发被拒、状态文件无法更新或输出根非法时，旧状态文件也可能保留。提交点与恢复说明见 ../reports/PUBLISH_RECOVERY_TESTS.md。遇到未知用户文件或链接请保留现场，用新输出根重试。
