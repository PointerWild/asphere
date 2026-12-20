# 配置导航

| 要做的事 | 使用文件 |
|---|---|
| 正常运行、调整长度或速度 | customer.ini。默认相对路径从工程根解析 |
| 复现原虚拟、B 或球冠 | examples/virtual.ini、examples/b_axis.ini、examples/tool_cap.ini。每份都是独立完整示例，保留原始文字和参数 |
| 复验旧合同 | legacy/ 下冻结配置。旧版 Ø19 请求用于拒绝测试 |
| 查询机械资料 | evidence/ 的三个 JSON 和两个 INI。程序不会自动合并或启用 |

程序只读选中的一份 INI。不要将测试或输出快照当作第二个日常配置。说明见 ../docs/CONFIGURATION_GUIDE_CN.md。
