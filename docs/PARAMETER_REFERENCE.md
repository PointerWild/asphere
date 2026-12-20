# CFG03 参数索引

输入 78 键，末行 C 速度由工件转速派生。数值为仿真假设单位。默认使用 B 点目标。球冠专用范围只在对应模式下有意义。下表取自本包的默认值和原 CFG02 参数记录，附适用条件。全部参数的依据、调用和影响见 reports/PARAMETER_EFFECTIVENESS.csv。历史试验见 evidence/CFG02_release/reports，不能替代本版回归。

|键|含义|当前值|类型和单位|允许域|适用与作用|
|---|---|---|---|---|---|
|project.config_schema_version|配置版本|1|integer · enum/contract|fixed 1|统一配置。仅按指定值校验，修改即拒绝|
|toolpath.path_mode|路径模式|FULL_DIAMETER|text · enum|LEGACY_HALF_DIAMETER or FULL_DIAMETER|统一配置。旧半径模式联改 D=0。仅全径支持 XZB|
|toolpath.direction|方向|LEFT_TO_RIGHT|text · enum/contract|fixed LEFT_TO_RIGHT|统一配置。仅按指定值校验，修改即拒绝|
|toolpath.pass_count|次数|1|integer · enum/contract|fixed 1|统一配置。仅按指定值校验，修改即拒绝|
|toolpath.geometry_scope|轮廓范围|CONDITIONAL_ASP_ONLY|text · enum/contract|fixed CONDITIONAL_ASP_ONLY|统一配置。仅按指定值校验，修改即拒绝|
|toolpath.machining_diameter|加工径|8.3|double · mm assumption|FULL: 0 < D <= min(8.3,2*conditional radius,ASP start diameter)， legacy=0|统一配置。限制 ASP 域。半径模式使用条件端点|
|motion.virtual_feed_mm_s|请求子午线进给|0.1|double · mm/s|finite >0， planner may clip or reject|统一配置。请求速度受动态约束限制|
|spindles.workpiece_rpm|工件转速|200|double · rpm|100..400 virtual only|所有主轴诊断。XZB 仅相位诊断。旧方言保留主轴信息|
|spindles.tool_rpm|工具转速|200|double · rpm|100..400 virtual only， output rounding must pass|所有主轴诊断。XZB 仅相位诊断。旧方言保留主轴信息|
|spindles.speed_status|转速证据|USER_AUTHORIZED_VIRTUAL|text · enum/contract|fixed USER_AUTHORIZED_VIRTUAL|统一配置。仅按指定值校验，修改即拒绝|
|virtual_motion.X_max_velocity|X速度上限|250|double · mm/s|0<value<=250 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.X_max_acceleration|X加速度上限|1250|double · mm/s²|0<value<=1250 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.Z_max_velocity|Z速度上限|250|double · mm/s|0<value<=250 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.Z_max_acceleration|Z加速度上限|1250|double · mm/s²|0<value<=1250 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.B_max_velocity|B速度上限|120|double · deg/s|0<value<=120 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.B_max_acceleration|B加速度上限|600|double · deg/s²|0<value<=600 inherited virtual envelope|统一配置。达到对应约束时限速或降加速度|
|virtual_motion.sample_period_s|请求采样周期|0.0005|double · s|finite >0， resource and midpoint gates apply|统一配置。重新规划运动采样和 NC 段数，XZB 最多 250000 段|
|virtual_motion.virtual_radial_acceleration_mm_s2|路径加速度上限|1.0|double · mm/s²|finite >0， clipped by feasible limit and safety factor|统一配置。受保守可行值限制|
|virtual_motion.radial_acceleration_status|加速度证据|DEMONSTRATION_ASSUMPTION_NOT_CUSTOMER_DATA|text · enum/contract|fixed DEMONSTRATION_ASSUMPTION_NOT_CUSTOMER_DATA|统一配置。仅按指定值校验，修改即拒绝|
|virtual_motion.jerk_status|Jerk证据|NOT_SUPPLIED|text · enum/contract|fixed NOT_SUPPLIED|统一配置。仅按指定值校验，修改即拒绝|
|virtual_motion.axis_mapping|轴映射证据|VIRTUAL_ONLY|text · enum/contract|fixed VIRTUAL_ONLY|统一配置。仅按指定值校验，修改即拒绝|
|sampling.geometry_sample_count|绘图点数|501|integer · count|3..1000001， full odd|统一配置。仅几何 CSV|
|sampling.constraint_check_count|约束网格数|2001|integer · count|2001,4001,6001,8001,10001|统一配置。两次约束扫描，不构成连续证明|
|asphere.R0|顶点曲率半径|2.377203|double · mm assumption|finite >0， actual conic domain checked|统一配置。条件非球面定义域内|
|asphere.K|圆锥常数|-0.7045751|double · dimensionless|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A2|非球面系数A2|0|double · mm^(1-2) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A4|非球面系数A4|-5.62133110E-03|double · mm^(1-4) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A6|非球面系数A6|-8.08413020E-04|double · mm^(1-6) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A8|非球面系数A8|1.09907010E-04|double · mm^(1-8) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A10|非球面系数A10|-8.53035550E-06|double · mm^(1-10) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A12|非球面系数A12|3.69096960E-07|double · mm^(1-12) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A14|非球面系数A14|-7.77312750E-09|double · mm^(1-14) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A16|非球面系数A16|0|double · mm^(1-16) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A18|非球面系数A18|0|double · mm^(1-18) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|asphere.A20|非球面系数A20|0|double · mm^(1-20) assumption|finite， actual conic domain and finite outputs checked|统一配置。条件非球面定义域内|
|workpiece_geometry.connection_radius|过渡圆弧半径|2|double · drawing length|finite >0|研究与合法性。研究 CSV，不外推至 NC|
|workpiece_geometry.connection_radius_start_diameter|过渡起始直径|8.3|double · drawing length, mm assumption|positive， geometry ordering， no widening 4.15|统一配置。R01 研究轮廓和尺寸顺序，禁止复合 NC，同时限制 ASP|
|workpiece_geometry.polish_diameter|抛光径|19|double · drawing length|positive， geometry order， no D19 permission|研究与合法性。研究 CSV，不外推至 NC|
|workpiece_geometry.platform_start_diameter|平台起始直径|11.6|double · drawing length|positive， ASP <= platform <= polish|研究与合法性。研究 CSV，不外推至 NC|
|workpiece_geometry.vertex_to_B_axis_center_distance|顶点至B轴距离|75.227|double · mm|假设模式 0..1000 mm，非行程限值|B 点与球冠。在参数化 B 工件支链一次应用，改变相对 X/Z 和动态约束|
|workpiece_geometry.conditional_asphere_end_radius|条件非球面半径|4.15|double · mm assumption|0<r<=4.15 and <= ASP diameter/2 and inside conic domain|统一配置。限制 ASP 域。半径模式使用条件端点|
|tool.outer_diameter|工具外径|3|double · drawing length|0 < OD ≤ 2R|仅球冠计算。点目标不应用。球冠假设需同时满足接触域与曲率条件|
|tool.installation_angle_deg|安装倾角|45|double · deg reported|&#124，α&#124， < 90° 且 cos α > d/R + 1e-10|仅球冠计算。点目标不应用。球冠假设需同时满足接触域与曲率条件|
|tool.contact_profile|接触轮廓|UNKNOWN|text · enum/contract|fixed UNKNOWN|统一配置。仅按指定值校验，修改即拒绝|
|tool.effective_contact_radius|实测有效半径|UNKNOWN|text · enum/contract|fixed UNKNOWN|无物理模型。必须为 UNKNOWN，数值输入拒绝|
|tool.angle_reference|角度参考|UNKNOWN|text · enum/contract|fixed UNKNOWN|统一配置。仅按指定值校验，修改即拒绝|
|tool.compensation|真实补偿|NOT_APPLIED|text · enum/contract|fixed NOT_APPLIED|统一配置。仅按指定值校验，修改即拒绝|
|additional_customer_tool_and_machine_data.tool_shape_R2|工具球面名义半径|2|double · mm reported|0 < R ≤ 1000 且 OD ≤ 2R|仅球冠计算。点目标不应用。球冠假设需同时满足接触域与曲率条件|
|additional_customer_tool_and_machine_data.tool_workface_inclination_deg|工作面倾角|45|double · deg reported|finite， datum unknown|无物理模型。保留原始记录，未应用|
|additional_customer_tool_and_machine_data.cantilever_distance_mm|悬臂长|67|double · mm reported|d ≤ H ≤ 1000|仅球冠计算。点目标不应用。球冠假设需同时满足接触域与曲率条件|
|additional_customer_tool_and_machine_data.b_axis_actual_rotation_center_offset_um|B中心偏移|5|double · µm reported|finite， direction unknown|无物理模型。保留原始记录，未应用|
|additional_customer_tool_and_machine_data.workpiece_axis_actual_rotation_center_offset_um|工件轴偏移|5|double · µm reported|finite， direction unknown|无物理模型。保留原始记录，未应用|
|additional_customer_tool_and_machine_data.controller_sync_compensation_ms|同步补偿能力|0.5|double · ms reported|finite， semantics unknown|无物理模型。保留原始记录，未应用|
|additional_customer_tool_and_machine_data.removal_amount_um_per_time_unit|单位时间去除量|0.01|double · µm/unknown time unit|finite， process model absent|无物理模型。保留原始记录，未应用|
|additional_customer_tool_and_machine_data.additional_data_status|原始数据证据|REPORTED_NOT_INTERPRETED_NOT_USED_IN_TRAJECTORY|text · enum/contract|fixed REPORTED_NOT_INTERPRETED_NOT_USED_IN_TRAJECTORY|统一配置。仅按指定值校验，修改即拒绝|
|identity.object_id|工件身份|WORKPIECE_ASPHERE|text · enum/contract|fixed WORKPIECE_ASPHERE|统一配置。仅按指定值校验，修改即拒绝|
|identity.source_image|源图名|test_part.png|text · identifier|nonempty， unverified metadata|统一配置。仅来源追溯，不能改变证据等级|
|identity.source_revision|源图版本|NOT_SHOWN|text · identifier|nonempty， unverified metadata|统一配置。仅来源追溯，不能改变证据等级|
|identity.approval_status|批准状态|NOT_VERIFIED|text · enum/contract|fixed NOT_VERIFIED|统一配置。仅按指定值校验，修改即拒绝|
|identity.length_unit|单位证据|UNCONFIRMED|text · enum/contract|fixed UNCONFIRMED|统一配置。仅按指定值校验，修改即拒绝|
|numerical.velocity_search_max_iterations|速度二分次数|80|integer · count|integer 80..160|统一配置。初次速度不可行才启动二分|
|numerical.acceleration_safety_factor|加速度保守系数|0.5|double · dimensionless|0<factor<=0.5|统一配置。可行加速度乘系数后取较小值|
|numerical.max_trajectory_segments|段数上限|2000000|integer · count|2..2000000， check after even adjustment|统一配置。不满足时拒绝发布|
|precision_targets.target_x_midpoint_error_mm|X中点目标|UNSPECIFIED|optional double · mm|UNSPECIFIED or positive finite， user target may only add restriction|统一配置。不满足时拒绝发布|
|precision_targets.target_z_midpoint_error_mm|Z中点目标|UNSPECIFIED|optional double · mm|UNSPECIFIED or positive finite， user target may only add restriction|统一配置。不满足时拒绝发布|
|kinematics.model|运动学模式|PARAMETRIC_KINEMATICS_SIM|text · enum|LEGACY_VIRTUAL / PARAMETRIC_KINEMATICS_SIM|统一配置。虚拟模式忽略 L，参数化 B 需显式拓扑假设|
|kinematics.hypothesis|机械假设|HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET|text · enum|NONE / HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET|统一配置。B 工件支链假设、全径、XZB 三者同时满足|
|kinematics.tool_hypothesis|工具假设|NONE|text · enum|NONE / HYPOTHETICAL_CAP_R2_OD_CHORD_FIXED_GAUGE|统一配置。额外启用球冠固定量规，需局部曲率与采样包络通过|
|output.dialect|NC 方言|GM5_XZB_CANDIDATE|text · enum|CUSTOMER_SIM_GCODE_R02 / GM5_XZB_CANDIDATE|统一配置。XZB 仅统一全径，参数化 B 必须选择 XZB|
|output.coordinate_decimals|坐标位数|9|integer · digits|fixed 9 CFG01|统一配置。仅按指定值校验，修改即拒绝|
|output.feed_decimals|进给位数|12|integer · digits|fixed 12 CFG01|统一配置。仅按指定值校验，修改即拒绝|
|output.simulation_only|仿真限制|true|bool · enum/contract|fixed true|统一配置。仅按指定值校验，修改即拒绝|
|output.production_approved|生产许可|false|bool · enum/contract|fixed false|统一配置。仅按指定值校验，修改即拒绝|
|output.allow_machine_export|机床导出|false|bool · enum/contract|fixed false|统一配置。仅按指定值校验，修改即拒绝|
|output.output_directory|输出目录|outputs|text · relative directory|outputs 或 outputs_ 后接 1 至 48 个英数、下划线、连字符|统一发布。独立指定根下的 latest 和 history，NC 内容不变|
|output.line_number_start|首行号|10|integer · integer|fixed 10|统一配置。仅按指定值校验，修改即拒绝|
|output.g56_line_number|基准行号|15|integer · integer|fixed 15|统一配置。仅按指定值校验，修改即拒绝|
|output.line_number_step|运动行号步长|10|integer · integer|fixed 10|统一配置。仅按指定值校验，修改即拒绝|
|virtual_motion.C_speed_deg_s|派生C角速度|1200|double · deg/s|6 × workpiece_rpm|派生，快照中可见。XZB 仅诊断。私有格式保留转速/相位|
