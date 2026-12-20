# CUSTOMER-VSIM-001 · R02 CFG03

[先看 Mac / CLion 快速开始](QUICK_START_CN.md)　[配置指南](docs/CONFIGURATION_GUIDE_CN.md)　[参数表](docs/PARAMETER_REFERENCE.md)　[验收](reports/CFG03_ACCEPTANCE_REPORT.md)

这是 C++17 离线轨迹工程。唯一日常配置是 config/customer.ini。默认采用 L=75.227 mm 的显式 B 轴假设和 XZB 候选输出。程序使用原非球面、V0.5 双支链、时间律、后处理及独立验证链。仅 CLI，不需要 Boost。建议使用支持 C++17 filesystem 的现代 GCC 或 Clang、CMake ≥3.16、Python 3.10+ 和 POSIX 本地文件系统。核心 C++ 运行无 Python 依赖。测试需 Python 及 Bash。可选研究绘图与高精度研究脚本另需 numpy、matplotlib 或 mpmath。

    python3 -B tools/verify_source.py
    ./run_project_a.sh --build
    ./run_project_a.sh --test
    ./run_project_a.sh --all --assume-mm-for-simulation

首行只在新解压且未编辑、未构建的源码树运行。交付清单校验文件集合与字节，包括配置。发布包不携带构建缓存、私人 IDE 配置和可误用的旧日常结果。实际默认输出另附 CFG03_Default_Run.tar.gz，解到独立空目录后可从源码根执行 python3 -B python/check_cfg03.py 样例目录/outputs。归档使用同一历史内部的硬链接节省空间，latest 与历史相互独立。不要解到工作工程的 outputs 内。

## 证据边界

历史报告按原文存入 evidence/CFG02_release，未迁移的早期原始证据仍在 evidence、inputs 和 research。旧命令、旧路径和旧版状态只用于追溯。重打包工具 tools/package_cfg03.py 只用于已冻结源码，目标是源码目录以外不存在的 ZIP。修改后若未重跑验收，历史报告不能作为新结果。包外最终校验记录以同批 CFG03_ARCHIVE_VERIFICATION.json 为准。

    EXPORT_SCOPE = SIMULATION_ONLY
    PHYSICAL_MACHINE_STATUS = BLOCKED
    GM5_NATIVE_COMPATIBILITY_STATUS = BLOCKED
    PRODUCTION_APPROVAL = NO-GO
