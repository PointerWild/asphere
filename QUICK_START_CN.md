# CFG03 · Mac / CLion 快速开始

**只改 config/customer.ini。只在离线模拟器里使用本工程的结果。** 本版从 75.227 mm 开始。每次保存 INI 后直接运行同一个程序。仅首次打开或源码有变化需要构建。请在新文件夹解压，不要覆盖已有 CFG02、用户改动或历史结果。

## 1　一次设置

| CLion 设置 | 填入值 |
|---|---|
| Target | project_code_a |
| Executable | project_code_a |
| Working directory | $ProjectFileDir$ |
| Program arguments | --all --assume-mm-for-simulation |

移除原来的 --config config/customer_b_hypothesis.ini。如果保留，旧文件存在时仍读它，缺失时会警告并转到 84.899 mm 示例。不要选 project_a_core。第一次在解压后的工程根目录打开 CMakeLists.txt。选择新的构建目录，勿复用 CFG02 生成的 build.ninja 或 CMakeCache.txt。若仍循环重载，先核对 Mac 日期与时区，再在 CLion 重置 CMake 缓存并重新加载。交付 ZIP 的成员时间已统一为 2020 年，Linux Ninja 已做重复构建验证。Mac 实机尚未复验。

## 2　识别此次结果

1. 看控制台的 CONFIG_FILE、VERTEX_TO_B_MM、B_DISTANCE_APPLIED 和 NC_DIALECT。默认应出现 75.227、YES_HYPOTHETICAL 和 GM5_XZB_CANDIDATE。
2. 确认退出码为 0、PUBLISH_STATUS=PASS，复制 RUN_ID。最新文件在 outputs/latest/machining.nc，历史文件在 outputs/history/run-对应ID/CUSTOMER_VSIM_001_SIM_ONLY.nc。输出根可改。不要进入旧的内层 outputs 目录选取多个 NC。
3. 把 RUN_ID 与 latest/Run_Manifest.json 的 run_id 和 outputs/Last_Attempt.json 的 latest_run_id 核对。确认后者 status 为 PASS。最后一次失败时，旧 latest 仍保留。Last_Attempt 缺失、写入受阻或 IN_PROGRESS 时，先核对控制台与清单，切勿把旧 NC 当成本次新结果。
4. CLion 可能保留旧标签页，请关闭重开最新文件。按下表检查第 2 行，再以 shasum -a 256 outputs/latest/machining.nc 核对 NC_SHA256。N15 只帮助辨认模型，不能代替完整校验。

| 相同 Ø8.3 参数，L (mm) | N15 G56 |
|---|---|
| 75.227 | X-67.207940682 Z-35.779335501 B56.536593238 |
| 84.899 | X-75.276692156 Z-40.118153180 B56.536593238 |
| 100 | X-87.874522594 Z-46.892396954 B56.536593238 |

默认 NC SHA256 为 d56f621d21055a08aef7552a558166da2139d0ce95ff6ed21bb4764235f78557。N15 采用预置起点。N20 是第一段终点，禁止复制其坐标到 N15。C 及工具相位见历史目录内 Spindle_Phase_Diagnostic.csv。

## 3　终端等价命令

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
    cmake --build build --parallel 4
    ctest --test-dir build --output-on-failure
    ./build/project_code_a --validate-config
    ./build/project_code_a --show-config
    ./build/project_code_a --all --assume-mm-for-simulation
    python3 -B python/check_cfg03.py outputs

最后一行只读复核当前 XZB 候选及对应历史，可能耗时十几秒。使用 Python 3.10+，不要加 -O。仅校验配置不能证明运动可行。成功后 history 每次约增加 274 MiB，latest 独立副本约 100 MiB，另需预留暂存空间。程序不清理旧记录。

## 4　切换示例

    ./build/project_code_a --all --assume-mm-for-simulation --config config/examples/virtual.ini
    ./build/project_code_a --all --assume-mm-for-simulation --config config/examples/b_axis.ini
    ./build/project_code_a --all --assume-mm-for-simulation --config config/examples/tool_cap.ini

依次为旧虚拟 XZBC、84.899 mm 点目标和 Ø4 假设球冠。每次成功都会切换同一输出根的 latest。去掉 --config 后恢复日常入口。旧半径、证据目录和单参数实验见 docs/CONFIGURATION_GUIDE_CN.md。

75.227 mm 仅为用户实测标量。B 承载工件、局部 +Z、相对 X/Z 和点目标仍为假设。默认不应用球冠、悬臂、偏心、同步或去除补偿。Ø19 禁止导出。GM5 兼容、碰撞、实机标定和生产均未放行。
