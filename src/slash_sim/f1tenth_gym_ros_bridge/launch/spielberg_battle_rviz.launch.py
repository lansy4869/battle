# -*- coding: utf-8 -*-
# =============================================================================
# Spielberg 仿真 launch：f1tenth_gym 仿真 + battle_fast2 规划器 + AC-ARPS 安全层
#                              + 可选全局 raceline advisor + RViz2 可视化
# -----------------------------------------------------------------------------
# 启动方式（宿主机）：
#   cd /home/wjh/下载/studies/slash_ws
#   scripts/run_spielberg_battle_rviz.sh [参数:=值 ...]
# 脚本会进 Docker 容器执行 ros2 launch，"$@" 透传到本文件，所以可直接覆盖
# 下面任意 DeclareLaunchArgument 的 default_value。
#
# 参数较多，按功能分块；每个参数注释格式：
#   名称 (默认值) —— 作用
#     ↑ 调大：...    ↓ 调小：...
# =============================================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # =========================================================================
        # 一、路径与可执行文件（一般不要改，除非换地图/换脚本位置）
        # =========================================================================

        # bridge_executable —— f1tenth_gym 仿真桥接节点的可执行文件路径（容器内）。
        #   只在换了 install 布局时才需要改。
        DeclareLaunchArgument(
            "bridge_executable",
            default_value="/workspace/slash_ws/install/f1tenth_gym_ros_bridge/lib/f1tenth_gym_ros_bridge/f1tenth_gym_bridge",
        ),

        # f1tenth_gym_pythonpath —— f110_gym Python 源码路径，注入 PYTHONPATH 才能导入 gym。
        #   缺它会报 No module named f110_gym。
        DeclareLaunchArgument(
            "f1tenth_gym_pythonpath",
            default_value="/workspace/End2Race/f1tenth_gym/gym",
        ),

        # rviz_config —— RViz2 预设配置文件路径。
        #   换配置可改变默认显示的 Display 列表。
        DeclareLaunchArgument(
            "rviz_config",
            default_value="/workspace/slash_ws/src/slash_sim/f1tenth_gym_ros_bridge/rviz/spielberg_battle.rviz",
        ),

        # map_base —— 地图文件名前缀（不含扩展名），桥接节点会读 map_base.yaml + map_base.png。
        #   换赛道改这里，例如 Spielberg → Spielberg_map。
        DeclareLaunchArgument(
            "map_base",
            default_value="/workspace/End2Race/f1tenth_racetracks/Spielberg/Spielberg_map",
        ),

        # centerline_csv —— 赛道中心线 CSV，用于起停位、进度计算、全局赛车线参考。
        DeclareLaunchArgument(
            "centerline_csv",
            default_value="/workspace/End2Race/f1tenth_racetracks/Spielberg/Spielberg_centerline.csv",
        ),

        # =========================================================================
        # 二、话题接线
        # =========================================================================

        # scan_topic —— battle_fast2 实际订阅的激光话题。
        #   默认 /scan_racing（181 点 ±90°，适配原启发式 180 点假设）。
        #   ↑ 用全量 /scan 会让原启发式因点数不匹配出问题；↓ 不要改。
        DeclareLaunchArgument("scan_topic", default_value="/scan_racing"),

        # drive_topic —— 规划器输出、桥接节点订阅的控制话题。
        DeclareLaunchArgument("drive_topic", default_value="/drive"),

        # shield_scan_topic (/scan) —— AC-ARPS 安全层用的激光话题。
        #   默认 /scan（全量 360°），shield 需要更宽视野做前向预测；
        #   与 scan_topic(/scan_racing, 181点) 区分：battle_fast2 用窄的，shield 用全量。
        DeclareLaunchArgument("shield_scan_topic", default_value="/scan"),

        # shield_marker_topic —— AC-ARPS 安全层可视化 marker 发布话题（RViz 用）。
        DeclareLaunchArgument("shield_marker_topic", default_value="/battle_fast2/ac_arps_markers"),

        # =========================================================================
        # 三、基础控制器（battle_fast2）
        # =========================================================================

        # use_reachability_core (false) —— 基础控制器走哪条线。
        #   false = 原 battle_fast2 启发式（论文主线）；true = R2-Gap-Lite 可达性核心。
        #   ↑ true：更现代的可达性判定，但不是论文主线；↓ false：原启发式。
        DeclareLaunchArgument("use_reachability_core", default_value="false"),

        # base_speed_scale (5.0) —— 基础速度系数，直道峰值速度 ≈ base_speed_scale (m/s)。
        #   ↑ 调大：直道更快、圈速提升，但入弯更难刹住、碰撞风险上升；
        #   ↓ 调小：更稳更慢。原 battle_fast2 默认 1.5（≈2.7 m/s），这里设 5.0 做高速实验。
        DeclareLaunchArgument("base_speed_scale", default_value="5.0"),

        # command_speed_limit (5.0) —— 规划器输出的硬速度上限（在 shield 之前裁剪）。
        #   ↑ 调大：放开规划器速度；↓ 调小：全局压速，比 shield_max_speed 更靠前。
        #   注意：command_speed_limit 是“普通限速”，不算 AC-ARPS 风险介入。
        DeclareLaunchArgument("command_speed_limit", default_value="5.0"),
        DeclareLaunchArgument("command_steering_limit", default_value="0.0"),

        # Minimum-curvature local trajectory planner. This is opt-in so A5 remains frozen.
        DeclareLaunchArgument("raceline_local_planner_enabled", default_value="false"),
        DeclareLaunchArgument(
            "raceline_local_trajectory_csv",
            default_value="/workspace/slash_ws/generated/spielberg/Spielberg_mincurv_raceline.csv",
        ),
        DeclareLaunchArgument("raceline_candidate_lookaheads_csv", default_value="2.0,3.5,5.0,7.0"),
        DeclareLaunchArgument("raceline_candidate_offsets_csv", default_value="-0.16,-0.08,0.0,0.08,0.16"),
        DeclareLaunchArgument("raceline_min_footprint_clearance", default_value="0.43"),
        DeclareLaunchArgument("raceline_footprint_uncertainty_margin", default_value="0.12"),
        DeclareLaunchArgument("raceline_trajectory_ds", default_value="0.10"),
        DeclareLaunchArgument("raceline_max_steering_angle", default_value="0.42"),
        DeclareLaunchArgument("raceline_max_steering_rate", default_value="10.0"),
        DeclareLaunchArgument("raceline_max_curvature_rate", default_value="3.0"),
        DeclareLaunchArgument("raceline_max_lateral_accel", default_value="8.0"),
        DeclareLaunchArgument("raceline_commit_time", default_value="0.40"),
        DeclareLaunchArgument("raceline_switch_confirm_frames", default_value="4"),
        DeclareLaunchArgument("raceline_switch_min_interval", default_value="0.20"),
        DeclareLaunchArgument("raceline_switch_cost_improvement", default_value="0.08"),
        DeclareLaunchArgument("raceline_trajectory_max_lateral_error", default_value="0.12"),
        DeclareLaunchArgument("raceline_fallback_enabled", default_value="true"),
        DeclareLaunchArgument("raceline_controller_lookahead_base", default_value="0.80"),
        DeclareLaunchArgument("raceline_controller_lookahead_gain", default_value="0.22"),
        DeclareLaunchArgument("raceline_steering_rate_limit", default_value="1.40"),
        DeclareLaunchArgument("raceline_steering_jerk_limit", default_value="18.0"),
        DeclareLaunchArgument("raceline_map_topic", default_value="/map"),
        DeclareLaunchArgument("raceline_odom_timeout", default_value="0.25"),
        DeclareLaunchArgument("raceline_scan_timeout", default_value="0.25"),
        DeclareLaunchArgument("raceline_projection_max_distance", default_value="2.5"),
        DeclareLaunchArgument("raceline_cost_reference_weight", default_value="5.0"),
        DeclareLaunchArgument("raceline_cost_heading_weight", default_value="1.0"),
        DeclareLaunchArgument("raceline_cost_curvature_weight", default_value="0.12"),
        DeclareLaunchArgument("raceline_cost_curvature_rate_weight", default_value="0.03"),
        DeclareLaunchArgument("raceline_cost_clearance_weight", default_value="0.08"),
        DeclareLaunchArgument("raceline_cost_progress_weight", default_value="0.02"),
        DeclareLaunchArgument("raceline_cost_switch_weight", default_value="0.12"),

        # Adaptive speed is opt-in. The original A5/iter012 speed path is unchanged
        # while disabled; 6/7 m/s experiments only raise hard_speed_limit explicitly.
        DeclareLaunchArgument("adaptive_speed_enabled", default_value="false"),
        DeclareLaunchArgument("adaptive_passthrough_ceiling_enabled", default_value="false"),
        DeclareLaunchArgument(
            "adaptive_speed_debug_topic",
            default_value="/battle_fast2/adaptive_speed_debug",
        ),
        DeclareLaunchArgument("adaptive_recovery_enabled", default_value="false"),
        DeclareLaunchArgument("adaptive_recovery_max_speed", default_value="1.20"),
        DeclareLaunchArgument("adaptive_recovery_min_clearance", default_value="0.05"),
        DeclareLaunchArgument("adaptive_recovery_max_steering_rate", default_value="1.40"),
        DeclareLaunchArgument(
            "adaptive_recovery_steering_ready_tolerance",
            default_value="0.03",
        ),
        DeclareLaunchArgument("adaptive_primary_fallback_enabled", default_value="true"),
        DeclareLaunchArgument("adaptive_primary_fallback_max_speed", default_value="1.20"),
        DeclareLaunchArgument("adaptive_primary_fallback_min_clearance", default_value="0.05"),
        DeclareLaunchArgument("adaptive_primary_fallback_min_front_clearance", default_value="0.45"),
        DeclareLaunchArgument("adaptive_alternative_clearance_improvement", default_value="0.05"),
        DeclareLaunchArgument("adaptive_recovery_scan_stride", default_value="1"),
        DeclareLaunchArgument("hard_speed_limit", default_value="5.0"),
        DeclareLaunchArgument("nominal_straight_speed", default_value="5.0"),
        DeclareLaunchArgument("minimum_speed", default_value="2.5"),
        DeclareLaunchArgument("preview_base_distance", default_value="2.0"),
        DeclareLaunchArgument("preview_time", default_value="1.2"),
        DeclareLaunchArgument("preview_min_distance", default_value="5.0"),
        DeclareLaunchArgument("preview_max_distance", default_value="12.0"),
        DeclareLaunchArgument("lateral_accel_limit", default_value="6.0"),
        DeclareLaunchArgument("lateral_accel_hard_limit", default_value="7.5"),
        DeclareLaunchArgument("clearance_hard", default_value="0.43"),
        DeclareLaunchArgument("clearance_free", default_value="0.75"),
        DeclareLaunchArgument("clearance_speed_min", default_value="3.0"),
        DeclareLaunchArgument("safe_deceleration", default_value="5.0"),
        DeclareLaunchArgument("emergency_deceleration", default_value="7.0"),
        DeclareLaunchArgument("stopping_margin", default_value="0.8"),
        DeclareLaunchArgument("control_delay", default_value="0.10"),
        DeclareLaunchArgument("max_acceleration", default_value="3.0"),
        DeclareLaunchArgument("max_deceleration", default_value="5.0"),
        DeclareLaunchArgument("exit_acceleration", default_value="3.5"),
        DeclareLaunchArgument("front_clearance_half_angle_deg", default_value="6.0"),
        DeclareLaunchArgument("dynamic_front_clearance_cone_enabled", default_value="false"),
        DeclareLaunchArgument("dynamic_front_clearance_base_half_angle_deg", default_value="6.0"),
        DeclareLaunchArgument("dynamic_front_clearance_min_half_angle_deg", default_value="6.0"),
        DeclareLaunchArgument("dynamic_front_clearance_max_half_angle_deg", default_value="14.0"),
        DeclareLaunchArgument("dynamic_front_clearance_k_delta_deg_per_rad", default_value="600.162"),
        DeclareLaunchArgument("dynamic_front_clearance_k_rate_deg_per_radps", default_value="4.433"),
        DeclareLaunchArgument("direction_clearance_envelope_enabled", default_value="false"),
        DeclareLaunchArgument("direction_clearance_envelope_window_s", default_value="0.20"),
        DeclareLaunchArgument("direction_clearance_corridor_gate_enabled", default_value="false"),
        DeclareLaunchArgument("direction_clearance_swept_path_gate_enabled", default_value="false"),
        DeclareLaunchArgument("direction_clearance_swept_path_full_scan_enabled", default_value="false"),

        # =========================================================================
        # 四、AC-ARPS 安全层 —— 开关与部署阶段
        #   阶段0 影子 / 阶段1 只减速 / 阶段2 +转角残差 / 阶段3 +在线保形余量
        # =========================================================================

        # shield_enabled (true) —— AC-ARPS 安全层总开关。
        #   false = 完全关闭（A 组基线，最快最危险）；true = 开启安全层。
        DeclareLaunchArgument("shield_enabled", default_value="true"),

        # shield_shadow_mode (true) —— 阶段0 影子模式。
        #   true = 只发 /ac_arps_debug 调试，不改 /drive 输出；
        #   false = 安全层实际接管输出。↑ 阶段0 必须 true。
        DeclareLaunchArgument("shield_shadow_mode", default_value="true"),

        # shield_speed_only (true) —— 阶段1：只允许改速度，转角 δ 永不修改。
        #   true = 只减速不改转向；false = 允许进入阶段2 的转角残差。
        #   ↑ true 更保守；↓ false 才会动方向盘。
        DeclareLaunchArgument("shield_speed_only", default_value="true"),

        # shield_adaptive_margin_enabled (false) —— 阶段3：在线保形余量。
        #   true = 安全半径随速度/曲率在线膨胀（q_t 自适应）；false = 固定余量。
        #   ↑ true 更安全但更慢、介入更重；↓ false 更激进。
        DeclareLaunchArgument("shield_adaptive_margin_enabled", default_value="false"),

        # shield_max_steering_residual (0.07) —— 阶段2：允许叠加在基础 δ 上的最大转角残差(rad)。
        #   ↑ 调大（如 0.105）：安全层能更用力纠偏，但转向更抖、可能破坏走线；
        #   ↓ 调小：纠偏能力弱，更接近只减速。仅 shield_speed_only:=false 时生效。
        DeclareLaunchArgument("shield_max_steering_residual", default_value="0.07"),

        # shield_max_speed (5.0) —— AC-ARPS 输出速度上限。
        #   ↑ 调大：放开安全层限速、更快但更危险；↓ 调小（如 2.7）：强制压速。
        #   这是“配置限速”，不算风险介入（与 command_speed_limit 区别在于位置）。
        DeclareLaunchArgument("shield_max_speed", default_value="5.0"),

        # =========================================================================
        # 五、AC-ARPS —— 在线保形余量（阶段3 相关）
        # =========================================================================

        # shield_max_conformal_margin (0.08) —— 保形余量 q_t 的膨胀上限(m)。
        #   ↑ 调大：最坏情况下安全半径更大、更保守更慢；
        #   ↓ 调小：余量上限低、更贴墙但更危险。
        DeclareLaunchArgument("shield_max_conformal_margin", default_value="0.08"),

        # shield_conformal_growth_rate (0.005) —— q_t 增长速率（每帧/单位速度的增加量）。
        #   ↑ 调大：危险时余量涨得快、介入更早更重；↓ 调小：反应慢、更激进。
        DeclareLaunchArgument("shield_conformal_growth_rate", default_value="0.005"),

        # shield_conformal_decay_rate (0.001) —— q_t 衰减速率（安全后回缩速度）。
        #   ↑ 调大：余量回缩快、解除限速快但可能反复横跳；
        #   ↓ 调小：余量 linger 久、限速持续更久更保守。
        DeclareLaunchArgument("shield_conformal_decay_rate", default_value="0.001"),

        # =========================================================================
        # 六、AC-ARPS —— TTC 门控与实测速度
        # =========================================================================

        # shield_ttc_clearance_gate (0.20) —— TTC 触发限速的净空门控(m)。
        #   只有“预测净空 < 此值 或 感知降级”时，TTC 才允许触发风险限速。
        #   ↑ 调大：TTC 更容易触发、更保守（高净空也限速）；↓ 调小：高净空短TTC不再误减速。
        #   之前 5m/s 误减速就是高净空下墙面相对距离变化触发 TTC，调小此值可缓解。
        DeclareLaunchArgument("shield_ttc_clearance_gate", default_value="0.20"),

        # shield_use_measured_speed (true) —— 预测初始速度是否用 /odom 实测速度。
        #   true = 用实测车速做前向预测（更准）；false = 用基础请求速度（易高估风险）。
        DeclareLaunchArgument("shield_use_measured_speed", default_value="true"),

        # shield_odom_topic (/odom) —— 实测速度来源话题。
        DeclareLaunchArgument("shield_odom_topic", default_value="/odom"),

        # shield_speed_filter_alpha (0.35) —— 实测速度一阶滤波系数(0~1)。
        #   ↑ 调大：更信任新测量、响应快但噪声大；↓ 调小：更平滑但滞后。
        DeclareLaunchArgument("shield_speed_filter_alpha", default_value="0.35"),

        # shield_state_timeout (0.25) —— 里程计/扫描超时阈值(s)。
        #   ↑ 调大：容忍更久无数据（可能用过期状态）；↓ 调小：更快判降级、更保守。
        DeclareLaunchArgument("shield_state_timeout", default_value="0.25"),

        # =========================================================================
        # 七、车辆几何（footprint 与净空计算用，实车量为准）
        # =========================================================================

        # shield_wheelbase (0.25) —— 轴距(m)，来自 vesc.yaml。
        #   ↑ 调大：转弯半径变大、预测轨迹更平；↓ 调小：更灵活。实车量为准，勿乱改。
        DeclareLaunchArgument("shield_wheelbase", default_value="0.25"),

        # vehicle_lf / vehicle_lr (0.125) —— 质心到前/后轴距离。
        # 两者、shield_wheelbase 与 gym 物理模型必须组成同一个固定车辆合同。
        DeclareLaunchArgument("vehicle_lf", default_value="0.125"),
        DeclareLaunchArgument("vehicle_lr", default_value="0.125"),

        # shield_vehicle_length (0.50) —— 车长(m)，footprint 净空计算用。
        #   ↑ 调大：footprint 更大、净空判得更紧更保守；↓ 调小：净空判松、更激进。
        DeclareLaunchArgument("shield_vehicle_length", default_value="0.50"),

        # shield_vehicle_width (0.29) —— 车宽(m)，同上。
        DeclareLaunchArgument("shield_vehicle_width", default_value="0.29"),

        # shield_laser_x_offset (0.12) —— 雷达相对车体几何中心的纵向偏移(m)。
        #   ↑ 调大：雷达更靠前假设，前方净空判得更乐观；↓ 调小/负：更靠后、更保守。
        DeclareLaunchArgument("shield_laser_x_offset", default_value="0.12"),

        # =========================================================================
        # 八、局部赛车线（外-内-外）—— 开关与强度
        # =========================================================================

        # racing_line_enabled (false) —— 局部赛车线层总开关。
        #   true = 在原 gap 目标角后融合外-内-外目标；false = 纯原 battle_fast2。
        DeclareLaunchArgument("racing_line_enabled", default_value="false"),

        # racing_line_strength (0.35) —— 赛车线目标角融合权重(0~1)。
        #   ↑ 调大：更贴合赛车线、走线更激进贴弯心；↓ 调小：更接近原控制器、更稳。
        DeclareLaunchArgument("racing_line_strength", default_value="0.1"),

        # racing_line_min_confidence (0.55) —— 启用赛车线的最低置信度(0~1)。
        #   ↑ 调大：只在边界/曲率很可信时才用赛车线（更保守，更多 fallback）；
        #   ↓ 调小：更容易启用、走线更激进但可能基于噪声。
        DeclareLaunchArgument("racing_line_min_confidence", default_value="0.85"),

        # racing_line_min_wall_clearance (0.55) —— 赛车线目标点离墙最小净空(m)。
        #   ↑ 调大：走线更靠中、更安全更慢；↓ 调小：更贴弯心、更激进危险。
        DeclareLaunchArgument("racing_line_min_wall_clearance", default_value="0.85"),

        # racing_line_max_lateral_bias (0.35) —— 赛车线最大横向偏置(m)，限制外-内-外幅度。
        #   ↑ 调大：允许更大外摆/内切、走线更激进；↓ 调小：摆动小、更接近中心线。
        DeclareLaunchArgument("racing_line_max_lateral_bias", default_value="0.1"),

        # racing_line_preview_distance (2.4) —— 赛车线目标前视距离(m)。
        #   ↑ 调大：目标更远、转向更平但响应滞后；↓ 调小：更灵敏但更抖。
        DeclareLaunchArgument("racing_line_preview_distance", default_value="10.0"),

        # racing_line_smoothing (0.65) —— 目标角平滑系数(0~1)。
        #   ↑ 调大：转向更平滑、jerk 小但滞后；↓ 调小：响应快但可能抖动。
        DeclareLaunchArgument("racing_line_smoothing", default_value="0.9"),

        # racing_debug (false) —— 赛车线调试输出开关（额外日志/marker）。
        DeclareLaunchArgument("racing_debug", default_value="true"),

        # =========================================================================
        # 九、局部赛车线 —— 曲率检测与相位（entry/apex/exit）
        # =========================================================================

        # racing_curve_enter_threshold (0.010) —— 判定“进入弯道”的曲率阈值(1/m)。
        #   ↑ 调大：只在更急的弯才进弯道相位（小弯当直道）；↓ 调小：更早识别入弯。
        DeclareLaunchArgument("racing_curve_enter_threshold", default_value="0.010"),

        # racing_curve_exit_threshold (0.0045) —— 判定“出弯”的曲率阈值(1/m)，低于此认为出弯。
        #   ↑ 调大：更早判出弯（可能误退出）；↓ 调小：出弯判定更保守、更晚。
        DeclareLaunchArgument("racing_curve_exit_threshold", default_value="0.0045"),

        # racing_straight_curvature_threshold (0.0055) —— 判定“直道”的曲率阈值(1/m)。
        #   ↑ 调大：更多路段当直道（走线更摆）；↓ 调小：更多路段当弯道。
        DeclareLaunchArgument("racing_straight_curvature_threshold", default_value="0.0055"),

        # racing_near/mid/far_lookahead —— 近/中/远三层前视距离(m)，用于分相位估计曲率。
        #   ↑ 调大：看得更远、走线更平但滞后；↓ 调小：更局部、更灵敏但噪声大。
        DeclareLaunchArgument("racing_near_lookahead", default_value="3.0"),
        DeclareLaunchArgument("racing_mid_lookahead", default_value="7.0"),
        DeclareLaunchArgument("racing_far_lookahead", default_value="12.0"),

        # racing_setup/apex/exit_bias_fraction —— 入弯准备/弯心/出弯相位的横向偏置比例(0~1)。
        #   ↑ 调大：该相位更靠外/更贴弯心、更激进；↓ 调小：更靠中、更稳。
        #   setup≈入弯外摆，apex≈弯心内切，exit≈出弯外摆。
        DeclareLaunchArgument("racing_setup_bias_fraction", default_value="0.65"),
        DeclareLaunchArgument("racing_apex_bias_fraction", default_value="0.70"),
        DeclareLaunchArgument("racing_exit_bias_fraction", default_value="0.55"),

        # racing_max_bias_step (0.09) —— 横向偏置每帧最大变化量(m)，限制相位切换抖动。
        #   ↑ 调大：相位切换更快、走线更急但可能抖；↓ 调小：切换更平滑但响应慢。
        DeclareLaunchArgument("racing_max_bias_step", default_value="0.09"),

        # racing_state_min_frames (16) —— 相位状态最短保持帧数，防抖。
        #   ↑ 调大：相位更稳、不易横跳但响应慢；↓ 调小：更灵敏但易抖。
        DeclareLaunchArgument("racing_state_min_frames", default_value="16"),

        # racing_obstacle_front_distance (1.2) —— 前方有障碍时禁用赛车线的前向距离(m)。
        #   ↑ 调大：更远就回退到原控制器（更安全）；↓ 调小：更近才回退、更激进。
        DeclareLaunchArgument("racing_obstacle_front_distance", default_value="1.2"),

        # =========================================================================
        # 十、局部赛车线 —— 曲率自适应速度
        # =========================================================================

        # racing_curvature_filter_alpha (0.5) —— 曲率一阶滤波系数(0~1)。
        #   ↑ 调大：曲率响应快但噪声大；↓ 调小：平滑但滞后。
        DeclareLaunchArgument("racing_curvature_filter_alpha", default_value="0.5"),

        # racing_curvature_speed_enable (true) —— 是否按曲率自适应降速。
        #   true = 弯道按横向加速度限速；false = 不限速（更激进）。
        DeclareLaunchArgument("racing_curvature_speed_enable", default_value="true"),

        # racing_max_lateral_accel (4.5) —— 允许最大横向加速度(m/s²)，曲率限速用 v≤sqrt(a_lat·R)。
        #   ↑ 调大：弯道允许更高速、更激进易滑；↓ 调小：弯道更慢更稳。
        DeclareLaunchArgument("racing_max_lateral_accel", default_value="4.5"),

        # racing_speed_margin_gain (0.0) —— 曲率限速的额外裕度增益。
        #   ↑ 调大：限速更松（更快）；↓ 调小/负：限速更严（更慢）。
        DeclareLaunchArgument("racing_speed_margin_gain", default_value="0.0"),

        # racing_min_forward_visibility (2.0) —— 赛车线启用所需最小前方可见距离(m)。
        #   ↑ 调大：可见性不足时更早回退（更保守）；↓ 调小：低可见也强行赛车线。
        DeclareLaunchArgument("racing_min_forward_visibility", default_value="2.0"),

        # =========================================================================
        # 十一、全局 raceline advisor —— 开关
        # =========================================================================

        # global_raceline_advisor_enabled (false) —— 全局 raceline advisor 节点总开关。
        #   true = 拉起 global_raceline_advisor_node，发布参考线/路径/速度状态；
        #   false = 不启动全局 advisor（用局部赛车线或纯反应式）。
        DeclareLaunchArgument("global_raceline_advisor_enabled", default_value="false"),

        # minimum_time_speed_advisor_enabled (true) —— 最小圈速速度剖面 advisor 开关。
        #   true = battle_fast2 读取全局速度剖面（这里用 mincurv 生成的 vx_mps）；false = 不用。
        DeclareLaunchArgument("minimum_time_speed_advisor_enabled", default_value="true"),

        # mpc_advisor_enabled (false) —— MPC advisor 开关（实验性，默认关）。
        DeclareLaunchArgument("mpc_advisor_enabled", default_value="false"),

        # advisor_candidate_scoring_enabled (false) —— advisor 候选评分开关。
        #   true = 对多个候选走线打分选最优；false = 不做候选评分。
        DeclareLaunchArgument("advisor_candidate_scoring_enabled", default_value="true"),

        # advisor_state_timeout (0.25) —— advisor 状态超时(s)，超时判降级回退。
        #   ↑ 调大：容忍更久无 advisor 数据；↓ 调小：更快回退更保守。
        DeclareLaunchArgument("advisor_state_timeout", default_value="0.25"),

        # =========================================================================
        # 十二、advisor —— 候选选择与平滑
        # =========================================================================

        # candidate_switch_hysteresis (0.20) —— 候选切换迟滞量，防频繁切换。
        #   ↑ 调大：更不易切换、走线更稳但响应慢；↓ 调小：更易切换、更灵敏但抖。
        DeclareLaunchArgument("candidate_switch_hysteresis", default_value="0.20"),

        # minimum_candidate_hold_time (0.25) —— 候选最短保持时间(s)。
        #   ↑ 调大：候选保持更久、更稳但响应慢；↓ 调小：更易换候选。
        DeclareLaunchArgument("minimum_candidate_hold_time", default_value="0.25"),

        # candidate_lateral_deadband (0.10) —— 候选横向死区(m)，小于此不切换。
        #   ↑ 调大：对小偏差不敏感、更稳；↓ 调小：更精细跟随但易抖。
        DeclareLaunchArgument("candidate_lateral_deadband", default_value="0.10"),

        # candidate_prediction_lookahead (2.5) —— 候选前向预测距离(m)，评估候选安全性。
        #   ↑ 调大：预测更远、更保守；↓ 调小：更短视、更激进。
        DeclareLaunchArgument("candidate_prediction_lookahead", default_value="2.5"),

        # =========================================================================
        # 十三、advisor —— 参考候选（直接用全局参考线作为候选）
        # =========================================================================

        # advisor_reference_candidate_enabled (false) —— 参考候选开关。
        #   ⚠ 验证表明开启会把车带太靠边、净空降到 0.19m，默认关，不建议开。
        DeclareLaunchArgument("advisor_reference_candidate_enabled", default_value="false"),

        # advisor_reference_candidate_min_clearance (0.45) —— 参考候选最小净空(m)。
        #   ↑ 调大：参考候选更靠中、更安全但走线弱；↓ 调小：更贴线、更危险。
        DeclareLaunchArgument("advisor_reference_candidate_min_clearance", default_value="0.45"),

        # =========================================================================
        # 十四、advisor —— guided 候选（沿参考线生成多前视候选）
        # =========================================================================

        # advisor_guided_candidate_enabled (false) —— guided 候选开关。
        DeclareLaunchArgument("advisor_guided_candidate_enabled", default_value="false"),

        # advisor_guided_lookaheads_csv (2.5,4.0,5.5,7.0) —— guided 候选前视距离列表(m)。
        #   ↑ 调大/增多：候选覆盖更远更密，计算更重；↓ 调小/减少：候选更局部。
        DeclareLaunchArgument("advisor_guided_lookaheads_csv", default_value="2.5,4.0,5.5,7.0"),

        # advisor_guided_lateral_offsets_csv (-0.10..0.10) —— guided 候选横向偏置列表(m)。
        #   ↑ 范围调大：候选横向覆盖更宽、更激进；↓ 调小：更靠中。
        DeclareLaunchArgument("advisor_guided_lateral_offsets_csv", default_value="-0.10,-0.05,0.0,0.05,0.10"),

        # advisor_guided_min_clearance (0.43) —— guided 候选最小净空(m)。
        #   ↑ 调大：候选更保守；↓ 调小：更贴墙危险。
        DeclareLaunchArgument("advisor_guided_min_clearance", default_value="0.43"),

        # advisor_guided_progress_margin (0.04) —— guided 候选进度裕度(m)，防候选倒退。
        #   ↑ 调大：更严格防倒退、更稳；↓ 调小：更宽松。
        DeclareLaunchArgument("advisor_guided_progress_margin", default_value="0.04"),

        # advisor_guided_length_margin (0.015) —— guided 候选弧长裕度(m)。
        #   ↑ 调大：候选间距更大、更稀疏；↓ 调小：更密集。
        DeclareLaunchArgument("advisor_guided_length_margin", default_value="0.015"),

        # advisor_guided_allowed_rate_margin (0.12) —— guided 候选允许的转向速率裕度(rad/s)。
        #   ↑ 调大：允许更抖的转向候选；↓ 调小：候选转向必须更平滑。
        DeclareLaunchArgument("advisor_guided_allowed_rate_margin", default_value="0.12"),

        # advisor_guided_allowed_jerk_margin (1.2) —— guided 候选允许的转向 jerk 裕度(rad/s²)。
        #   ↑ 调大：允许更高 jerk 候选；↓ 调小：候选必须更柔顺。
        DeclareLaunchArgument("advisor_guided_allowed_jerk_margin", default_value="1.2"),

        # advisor_guided_max_angle_delta (0.06) —— guided 候选相对参考的最大转角偏差(rad)。
        #   ↑ 调大：候选可更偏离参考、更激进；↓ 调小：候选更贴参考、更稳。
        DeclareLaunchArgument("advisor_guided_max_angle_delta", default_value="0.06"),

        # =========================================================================
        # 十五、advisor —— 转向速率限制与死区
        # =========================================================================

        # advisor_steering_rate_limit (0.0) —— advisor 转向速率上限(rad/s)，0=不限。
        #   ⚠ 验证表明全段限速率（如2.2）会造成入弯转向延迟、净空降到0.117m，慎用。
        #   ↑ 调大：限速更松；↓ 调小(>0)：转向更慢更平滑但可能延迟入弯。
        DeclareLaunchArgument("advisor_steering_rate_limit", default_value="0.0"),

        # advisor_rate_limit_curvature_threshold (0.18) —— 仅在曲率高于此值时才施加转向速率限制(1/m)。
        #   ↑ 调大：只在更急弯限速（直道更自由）；↓ 调小：更多路段限速。
        DeclareLaunchArgument("advisor_rate_limit_curvature_threshold", default_value="0.18"),

        # advisor_steering_deadband (0.0) —— 转向死区(rad)，小于此不输出转向变化。
        #   ⚠ 验证表明 0.015 会带来阶跃、转向率升到1.72rad/s，慎用。
        #   ↑ 调大：小转向被吃掉、zero-crossing少但阶跃；↓ 0：不设死区。
        DeclareLaunchArgument("advisor_steering_deadband", default_value="0.0"),

        # =========================================================================
        # 十六、速度 advisor —— 前视预览
        # =========================================================================

        # speed_advisor_preview_base_m (4.0) —— 速度预览基础距离(m)。
        #   ↑ 调大：用更远处的参考速度、更早减速；↓ 调小：更局部、响应晚。
        DeclareLaunchArgument("speed_advisor_preview_base_m", default_value="4.0"),

        # speed_advisor_preview_time_s (1.0) —— 速度预览时间窗(s)，预览距离=base+v·time。
        #   ↑ 调大：高速时看得更远、更早减速；↓ 调小：更短视。
        DeclareLaunchArgument("speed_advisor_preview_time_s", default_value="1.0"),

        # =========================================================================
        # 十七、全局参考线文件与 advisor 节点脚本
        # =========================================================================

        # global_trajectory_csv —— 全局 raceline/advisor 用的轨迹 CSV（容器内路径）。
        #   换走线文件改这里，例如 Spielberg_min_time_raceline.csv 或
        #   Spielberg_fixed5_shortest_safe_delta_gain.csv（iter_012 用的那条）。
        DeclareLaunchArgument(
            "global_trajectory_csv",
            default_value="/workspace/slash_ws/generated/spielberg/Spielberg_mincurv_raceline.csv",
        ),

        # advisor_odom_topic (/odom) —— advisor 读取车体位姿的话题。
        DeclareLaunchArgument("advisor_odom_topic", default_value="/odom"),

        # global_raceline_advisor_script —— advisor 节点 Python 脚本路径（容器内）。
        DeclareLaunchArgument(
            "global_raceline_advisor_script",
            default_value="/workspace/slash_ws/src/slash_navigation/roboracer_china_2025/roboracer_china_2025/global_raceline_advisor_node.py",
        ),

        # =========================================================================
        # 十八、全局赛车线偏置（racing_global，另一种全局走线方式）
        # =========================================================================

        # racing_global_enabled (false) —— 全局偏置走线开关（基于 centerline 整体偏移）。
        #   true = 沿 centerline 加固定横向偏置做外-内-外；false = 不用。
        DeclareLaunchArgument("racing_global_enabled", default_value="false"),

        # racing_global_lateral_bias (0.24) —— 全局走线横向偏置(m)。
        #   ↑ 调大：更靠外/更激进；↓ 调小：更靠中。
        DeclareLaunchArgument("racing_global_lateral_bias", default_value="0.24"),

        # racing_global_prepare_distance (8.0) —— 入弯前准备距离(m)，提前开始外摆。
        #   ↑ 调大：更早外摆、走线更顺但更早偏离中心；↓ 调小：更晚准备、更急。
        DeclareLaunchArgument("racing_global_prepare_distance", default_value="8.0"),

        # racing_global_lookahead (3.2) —— 全局走线前视距离(m)。
        #   ↑ 调大：更远、更平但滞后；↓ 调小：更灵敏但抖。
        DeclareLaunchArgument("racing_global_lookahead", default_value="3.2"),

        # =========================================================================
        # 十九、仿真运行时与日志
        # =========================================================================

        # auto_reset_on_collision (true) —— 仿真碰撞后自动重置 episode。
        #   true = 撞墙后自动复位继续跑（适合长期可视化）；false = 撞后停住。
        DeclareLaunchArgument("auto_reset_on_collision", default_value="true"),

        # battle_log_level (warn) —— battle_fast2 节点日志级别(debug/info/warn/error)。
        #   ↑ debug：日志爆炸（含逐帧 print）；↓ warn：默认，只打印警告，干净。
        DeclareLaunchArgument("battle_log_level", default_value="warn"),

        # use_rviz (true) —— 是否启动 RViz2。
        #   false = headless（录包/批量测试用）；true = 带 GUI。
        DeclareLaunchArgument("use_rviz", default_value="true"),

        # battle_fast2_script —— battle_fast2 节点 Python 脚本路径（容器内）。
        DeclareLaunchArgument(
            "battle_fast2_script",
            default_value="/workspace/slash_ws/src/slash_navigation/roboracer_china_2025/roboracer_china_2025/battle_fast2_node.py",
        ),

        # =========================================================================
        # 进程 1：f1tenth_gym 仿真桥接节点（发布 /scan /scan_racing /odom /map /tf，订阅 /drive）
        # =========================================================================
        ExecuteProcess(
            cmd=[
                LaunchConfiguration("bridge_executable"),
                "--ros-args",
                "-r", "__node:=f1tenth_gym_bridge",
                "-p", ["map_base:=", LaunchConfiguration("map_base")],
                "-p", ["centerline_csv:=", LaunchConfiguration("centerline_csv")],
                "-p", ["drive_topic:=", LaunchConfiguration("drive_topic")],
                "-p", "scan_topic:=/scan",                  # 全量 360° scan，给 RViz/shield
                "-p", "racing_scan_topic:=/scan_racing",    # 裁成 181 点 ±90°，给 battle_fast2
                "-p", ["vehicle_length:=", LaunchConfiguration("shield_vehicle_length")],
                "-p", ["vehicle_width:=", LaunchConfiguration("shield_vehicle_width")],
                "-p", ["vehicle_wheelbase:=", LaunchConfiguration("shield_wheelbase")],
                "-p", ["vehicle_lf:=", LaunchConfiguration("vehicle_lf")],
                "-p", ["vehicle_lr:=", LaunchConfiguration("vehicle_lr")],
                "-p", ["laser_x_offset:=", LaunchConfiguration("shield_laser_x_offset")],
                "-p", ["auto_reset_on_collision:=", LaunchConfiguration("auto_reset_on_collision")],
            ],
            output="screen",
            additional_env={
                "PYTHONPATH": [
                    EnvironmentVariable("PYTHONPATH", default_value=""),
                    ":",
                    LaunchConfiguration("f1tenth_gym_pythonpath"),
                    ":/workspace/slash_ws/install/f1tenth_gym_ros_bridge/lib/python3.8/site-packages",
                    ":/workspace/slash_ws/build/f1tenth_gym_ros_bridge",
                ],
            },
        ),

        # =========================================================================
        # 进程 2：battle_fast2 规划器（含局部赛车线 + AC-ARPS 安全层 + advisor 接入）
        # =========================================================================
        ExecuteProcess(
            cmd=[
                "python3",
                LaunchConfiguration("battle_fast2_script"),
                "--ros-args",
                "-r", "__node:=battle_fast2_node",
                "-p", ["scan_topic:=", LaunchConfiguration("scan_topic")],
                "-p", ["drive_topic:=", LaunchConfiguration("drive_topic")],
                "-p", "marker_topic:=/battle_fast2/arrow_marker",
                "-p", "debug_scan_topic:=/battle_fast2/front_scan",
                "-p", "front_clearance_topic:=/battle_fast2/front_clearance_m",
                "-p", "risk_min_margin_topic:=/battle_fast2/risk_min_margin_m",
                "-p", "reactive_speed_limit_topic:=/battle_fast2/reactive_speed_limit_mps",
                # —— 基础控制器 ——
                "-p", ["base_speed_scale:=", LaunchConfiguration("base_speed_scale")],
                "-p", ["command_speed_limit:=", LaunchConfiguration("command_speed_limit")],
                "-p", ["command_steering_limit:=", LaunchConfiguration("command_steering_limit")],
                "-p", ["raceline_local_planner_enabled:=", LaunchConfiguration("raceline_local_planner_enabled")],
                "-p", ["raceline_local_trajectory_csv:=", LaunchConfiguration("raceline_local_trajectory_csv")],
                "-p", ["raceline_candidate_lookaheads_csv:=", LaunchConfiguration("raceline_candidate_lookaheads_csv")],
                "-p", ["raceline_candidate_offsets_csv:=", LaunchConfiguration("raceline_candidate_offsets_csv")],
                "-p", ["raceline_min_footprint_clearance:=", LaunchConfiguration("raceline_min_footprint_clearance")],
                "-p", ["raceline_footprint_uncertainty_margin:=", LaunchConfiguration("raceline_footprint_uncertainty_margin")],
                "-p", ["raceline_trajectory_ds:=", LaunchConfiguration("raceline_trajectory_ds")],
                "-p", ["raceline_max_steering_angle:=", LaunchConfiguration("raceline_max_steering_angle")],
                "-p", ["raceline_max_steering_rate:=", LaunchConfiguration("raceline_max_steering_rate")],
                "-p", ["raceline_max_curvature_rate:=", LaunchConfiguration("raceline_max_curvature_rate")],
                "-p", ["raceline_max_lateral_accel:=", LaunchConfiguration("raceline_max_lateral_accel")],
                "-p", ["raceline_commit_time:=", LaunchConfiguration("raceline_commit_time")],
                "-p", ["raceline_switch_confirm_frames:=", LaunchConfiguration("raceline_switch_confirm_frames")],
                "-p", ["raceline_switch_min_interval:=", LaunchConfiguration("raceline_switch_min_interval")],
                "-p", ["raceline_switch_cost_improvement:=", LaunchConfiguration("raceline_switch_cost_improvement")],
                "-p", ["raceline_trajectory_max_lateral_error:=", LaunchConfiguration("raceline_trajectory_max_lateral_error")],
                "-p", ["raceline_fallback_enabled:=", LaunchConfiguration("raceline_fallback_enabled")],
                "-p", ["raceline_controller_lookahead_base:=", LaunchConfiguration("raceline_controller_lookahead_base")],
                "-p", ["raceline_controller_lookahead_gain:=", LaunchConfiguration("raceline_controller_lookahead_gain")],
                "-p", ["raceline_steering_rate_limit:=", LaunchConfiguration("raceline_steering_rate_limit")],
                "-p", ["raceline_steering_jerk_limit:=", LaunchConfiguration("raceline_steering_jerk_limit")],
                "-p", ["raceline_map_topic:=", LaunchConfiguration("raceline_map_topic")],
                "-p", ["raceline_odom_timeout:=", LaunchConfiguration("raceline_odom_timeout")],
                "-p", ["raceline_scan_timeout:=", LaunchConfiguration("raceline_scan_timeout")],
                "-p", ["raceline_projection_max_distance:=", LaunchConfiguration("raceline_projection_max_distance")],
                "-p", ["raceline_cost_reference_weight:=", LaunchConfiguration("raceline_cost_reference_weight")],
                "-p", ["raceline_cost_heading_weight:=", LaunchConfiguration("raceline_cost_heading_weight")],
                "-p", ["raceline_cost_curvature_weight:=", LaunchConfiguration("raceline_cost_curvature_weight")],
                "-p", ["raceline_cost_curvature_rate_weight:=", LaunchConfiguration("raceline_cost_curvature_rate_weight")],
                "-p", ["raceline_cost_clearance_weight:=", LaunchConfiguration("raceline_cost_clearance_weight")],
                "-p", ["raceline_cost_progress_weight:=", LaunchConfiguration("raceline_cost_progress_weight")],
                "-p", ["raceline_cost_switch_weight:=", LaunchConfiguration("raceline_cost_switch_weight")],
                "-p", ["adaptive_speed_enabled:=", LaunchConfiguration("adaptive_speed_enabled")],
                "-p", ["adaptive_passthrough_ceiling_enabled:=", LaunchConfiguration("adaptive_passthrough_ceiling_enabled")],
                "-p", ["adaptive_speed_debug_topic:=", LaunchConfiguration("adaptive_speed_debug_topic")],
                "-p", ["adaptive_recovery_enabled:=", LaunchConfiguration("adaptive_recovery_enabled")],
                "-p", ["adaptive_recovery_max_speed:=", LaunchConfiguration("adaptive_recovery_max_speed")],
                "-p", ["adaptive_recovery_min_clearance:=", LaunchConfiguration("adaptive_recovery_min_clearance")],
                "-p", ["adaptive_recovery_max_steering_rate:=", LaunchConfiguration("adaptive_recovery_max_steering_rate")],
                "-p", ["adaptive_recovery_steering_ready_tolerance:=", LaunchConfiguration("adaptive_recovery_steering_ready_tolerance")],
                "-p", ["adaptive_primary_fallback_enabled:=", LaunchConfiguration("adaptive_primary_fallback_enabled")],
                "-p", ["adaptive_primary_fallback_max_speed:=", LaunchConfiguration("adaptive_primary_fallback_max_speed")],
                "-p", ["adaptive_primary_fallback_min_clearance:=", LaunchConfiguration("adaptive_primary_fallback_min_clearance")],
                "-p", ["adaptive_primary_fallback_min_front_clearance:=", LaunchConfiguration("adaptive_primary_fallback_min_front_clearance")],
                "-p", ["adaptive_alternative_clearance_improvement:=", LaunchConfiguration("adaptive_alternative_clearance_improvement")],
                "-p", ["adaptive_recovery_scan_stride:=", LaunchConfiguration("adaptive_recovery_scan_stride")],
                "-p", ["hard_speed_limit:=", LaunchConfiguration("hard_speed_limit")],
                "-p", ["nominal_straight_speed:=", LaunchConfiguration("nominal_straight_speed")],
                "-p", ["minimum_speed:=", LaunchConfiguration("minimum_speed")],
                "-p", ["preview_base_distance:=", LaunchConfiguration("preview_base_distance")],
                "-p", ["preview_time:=", LaunchConfiguration("preview_time")],
                "-p", ["preview_min_distance:=", LaunchConfiguration("preview_min_distance")],
                "-p", ["preview_max_distance:=", LaunchConfiguration("preview_max_distance")],
                "-p", ["lateral_accel_limit:=", LaunchConfiguration("lateral_accel_limit")],
                "-p", ["lateral_accel_hard_limit:=", LaunchConfiguration("lateral_accel_hard_limit")],
                "-p", ["clearance_hard:=", LaunchConfiguration("clearance_hard")],
                "-p", ["clearance_free:=", LaunchConfiguration("clearance_free")],
                "-p", ["clearance_speed_min:=", LaunchConfiguration("clearance_speed_min")],
                "-p", ["safe_deceleration:=", LaunchConfiguration("safe_deceleration")],
                "-p", ["emergency_deceleration:=", LaunchConfiguration("emergency_deceleration")],
                "-p", ["stopping_margin:=", LaunchConfiguration("stopping_margin")],
                "-p", ["control_delay:=", LaunchConfiguration("control_delay")],
                "-p", ["max_acceleration:=", LaunchConfiguration("max_acceleration")],
                "-p", ["max_deceleration:=", LaunchConfiguration("max_deceleration")],
                "-p", ["exit_acceleration:=", LaunchConfiguration("exit_acceleration")],
                "-p", ["front_clearance_half_angle_deg:=", LaunchConfiguration("front_clearance_half_angle_deg")],
                "-p", ["dynamic_front_clearance_cone_enabled:=", LaunchConfiguration("dynamic_front_clearance_cone_enabled")],
                "-p", ["dynamic_front_clearance_base_half_angle_deg:=", LaunchConfiguration("dynamic_front_clearance_base_half_angle_deg")],
                "-p", ["dynamic_front_clearance_min_half_angle_deg:=", LaunchConfiguration("dynamic_front_clearance_min_half_angle_deg")],
                "-p", ["dynamic_front_clearance_max_half_angle_deg:=", LaunchConfiguration("dynamic_front_clearance_max_half_angle_deg")],
                "-p", ["dynamic_front_clearance_k_delta_deg_per_rad:=", LaunchConfiguration("dynamic_front_clearance_k_delta_deg_per_rad")],
                "-p", ["dynamic_front_clearance_k_rate_deg_per_radps:=", LaunchConfiguration("dynamic_front_clearance_k_rate_deg_per_radps")],
                "-p", ["direction_clearance_envelope_enabled:=", LaunchConfiguration("direction_clearance_envelope_enabled")],
                "-p", ["direction_clearance_envelope_window_s:=", LaunchConfiguration("direction_clearance_envelope_window_s")],
                "-p", ["direction_clearance_corridor_gate_enabled:=", LaunchConfiguration("direction_clearance_corridor_gate_enabled")],
                "-p", ["direction_clearance_swept_path_gate_enabled:=", LaunchConfiguration("direction_clearance_swept_path_gate_enabled")],
                "-p", ["direction_clearance_swept_path_full_scan_enabled:=", LaunchConfiguration("direction_clearance_swept_path_full_scan_enabled")],
                # —— 局部赛车线 ——
                "-p", ["racing_line_enabled:=", LaunchConfiguration("racing_line_enabled")],
                "-p", ["racing_line_strength:=", LaunchConfiguration("racing_line_strength")],
                "-p", ["racing_line_min_confidence:=", LaunchConfiguration("racing_line_min_confidence")],
                "-p", ["racing_line_min_wall_clearance:=", LaunchConfiguration("racing_line_min_wall_clearance")],
                "-p", ["racing_line_max_lateral_bias:=", LaunchConfiguration("racing_line_max_lateral_bias")],
                "-p", ["racing_line_preview_distance:=", LaunchConfiguration("racing_line_preview_distance")],
                "-p", ["racing_line_smoothing:=", LaunchConfiguration("racing_line_smoothing")],
                "-p", ["racing_debug:=", LaunchConfiguration("racing_debug")],
                "-p", ["racing_curve_enter_threshold:=", LaunchConfiguration("racing_curve_enter_threshold")],
                "-p", ["racing_curve_exit_threshold:=", LaunchConfiguration("racing_curve_exit_threshold")],
                "-p", ["racing_straight_curvature_threshold:=", LaunchConfiguration("racing_straight_curvature_threshold")],
                "-p", ["racing_near_lookahead:=", LaunchConfiguration("racing_near_lookahead")],
                "-p", ["racing_mid_lookahead:=", LaunchConfiguration("racing_mid_lookahead")],
                "-p", ["racing_far_lookahead:=", LaunchConfiguration("racing_far_lookahead")],
                "-p", ["racing_setup_bias_fraction:=", LaunchConfiguration("racing_setup_bias_fraction")],
                "-p", ["racing_apex_bias_fraction:=", LaunchConfiguration("racing_apex_bias_fraction")],
                "-p", ["racing_exit_bias_fraction:=", LaunchConfiguration("racing_exit_bias_fraction")],
                "-p", ["racing_max_bias_step:=", LaunchConfiguration("racing_max_bias_step")],
                "-p", ["racing_state_min_frames:=", LaunchConfiguration("racing_state_min_frames")],
                "-p", ["racing_obstacle_front_distance:=", LaunchConfiguration("racing_obstacle_front_distance")],
                "-p", ["racing_curvature_filter_alpha:=", LaunchConfiguration("racing_curvature_filter_alpha")],
                "-p", ["racing_curvature_speed_enable:=", LaunchConfiguration("racing_curvature_speed_enable")],
                "-p", ["racing_max_lateral_accel:=", LaunchConfiguration("racing_max_lateral_accel")],
                "-p", ["racing_speed_margin_gain:=", LaunchConfiguration("racing_speed_margin_gain")],
                "-p", ["racing_min_forward_visibility:=", LaunchConfiguration("racing_min_forward_visibility")],
                # —— 全局 advisor 接入 ——
                "-p", ["global_raceline_advisor_enabled:=", LaunchConfiguration("global_raceline_advisor_enabled")],
                "-p", ["minimum_time_speed_advisor_enabled:=", LaunchConfiguration("minimum_time_speed_advisor_enabled")],
                "-p", ["mpc_advisor_enabled:=", LaunchConfiguration("mpc_advisor_enabled")],
                "-p", ["advisor_candidate_scoring_enabled:=", LaunchConfiguration("advisor_candidate_scoring_enabled")],
                "-p", "global_raceline_state_topic:=/global_raceline_advisor/state",
                "-p", "global_speed_state_topic:=/global_speed_advisor/state",
                "-p", ["advisor_state_timeout:=", LaunchConfiguration("advisor_state_timeout")],
                "-p", ["candidate_switch_hysteresis:=", LaunchConfiguration("candidate_switch_hysteresis")],
                "-p", ["minimum_candidate_hold_time:=", LaunchConfiguration("minimum_candidate_hold_time")],
                "-p", ["candidate_lateral_deadband:=", LaunchConfiguration("candidate_lateral_deadband")],
                "-p", ["candidate_prediction_lookahead:=", LaunchConfiguration("candidate_prediction_lookahead")],
                "-p", ["advisor_reference_candidate_enabled:=", LaunchConfiguration("advisor_reference_candidate_enabled")],
                "-p", ["advisor_reference_candidate_min_clearance:=", LaunchConfiguration("advisor_reference_candidate_min_clearance")],
                "-p", ["advisor_guided_candidate_enabled:=", LaunchConfiguration("advisor_guided_candidate_enabled")],
                "-p", ["advisor_global_trajectory_csv:=", LaunchConfiguration("global_trajectory_csv")],
                "-p", ["advisor_guided_lookaheads_csv:=", LaunchConfiguration("advisor_guided_lookaheads_csv")],
                "-p", ["advisor_guided_lateral_offsets_csv:=", LaunchConfiguration("advisor_guided_lateral_offsets_csv")],
                "-p", ["advisor_guided_min_clearance:=", LaunchConfiguration("advisor_guided_min_clearance")],
                "-p", ["advisor_guided_progress_margin:=", LaunchConfiguration("advisor_guided_progress_margin")],
                "-p", ["advisor_guided_length_margin:=", LaunchConfiguration("advisor_guided_length_margin")],
                "-p", ["advisor_guided_allowed_rate_margin:=", LaunchConfiguration("advisor_guided_allowed_rate_margin")],
                "-p", ["advisor_guided_allowed_jerk_margin:=", LaunchConfiguration("advisor_guided_allowed_jerk_margin")],
                "-p", ["advisor_guided_max_angle_delta:=", LaunchConfiguration("advisor_guided_max_angle_delta")],
                "-p", ["advisor_steering_rate_limit:=", LaunchConfiguration("advisor_steering_rate_limit")],
                "-p", ["advisor_rate_limit_curvature_threshold:=", LaunchConfiguration("advisor_rate_limit_curvature_threshold")],
                "-p", ["advisor_steering_deadband:=", LaunchConfiguration("advisor_steering_deadband")],
                # —— 全局赛车线偏置 ——
                "-p", ["racing_global_centerline_csv:=", LaunchConfiguration("centerline_csv")],
                "-p", ["racing_global_enabled:=", LaunchConfiguration("racing_global_enabled")],
                "-p", ["racing_global_lateral_bias:=", LaunchConfiguration("racing_global_lateral_bias")],
                "-p", ["racing_global_prepare_distance:=", LaunchConfiguration("racing_global_prepare_distance")],
                "-p", ["racing_global_lookahead:=", LaunchConfiguration("racing_global_lookahead")],
                # —— AC-ARPS 安全层 ——
                "-p", ["use_reachability_core:=", LaunchConfiguration("use_reachability_core")],
                "-p", ["shield_enabled:=", LaunchConfiguration("shield_enabled")],
                "-p", ["shield_shadow_mode:=", LaunchConfiguration("shield_shadow_mode")],
                "-p", ["shield_speed_only:=", LaunchConfiguration("shield_speed_only")],
                "-p", ["shield_adaptive_margin_enabled:=", LaunchConfiguration("shield_adaptive_margin_enabled")],
                "-p", ["shield_max_steering_residual:=", LaunchConfiguration("shield_max_steering_residual")],
                "-p", ["shield_max_speed:=", LaunchConfiguration("shield_max_speed")],
                "-p", ["shield_scan_topic:=", LaunchConfiguration("shield_scan_topic")],
                "-p", ["shield_marker_topic:=", LaunchConfiguration("shield_marker_topic")],
                "-p", ["shield_max_conformal_margin:=", LaunchConfiguration("shield_max_conformal_margin")],
                "-p", ["shield_conformal_growth_rate:=", LaunchConfiguration("shield_conformal_growth_rate")],
                "-p", ["shield_conformal_decay_rate:=", LaunchConfiguration("shield_conformal_decay_rate")],
                "-p", ["shield_ttc_clearance_gate:=", LaunchConfiguration("shield_ttc_clearance_gate")],
                "-p", ["shield_use_measured_speed:=", LaunchConfiguration("shield_use_measured_speed")],
                "-p", ["shield_odom_topic:=", LaunchConfiguration("shield_odom_topic")],
                "-p", ["shield_speed_filter_alpha:=", LaunchConfiguration("shield_speed_filter_alpha")],
                "-p", ["shield_state_timeout:=", LaunchConfiguration("shield_state_timeout")],
                "-p", ["shield_wheelbase:=", LaunchConfiguration("shield_wheelbase")],
                "-p", ["shield_vehicle_length:=", LaunchConfiguration("shield_vehicle_length")],
                "-p", ["shield_vehicle_width:=", LaunchConfiguration("shield_vehicle_width")],
                "-p", ["shield_laser_x_offset:=", LaunchConfiguration("shield_laser_x_offset")],
                "--log-level", LaunchConfiguration("battle_log_level"),
            ],
            output="log",
        ),

        # =========================================================================
        # 进程 3：全局 raceline advisor 节点（仅 global_raceline_advisor_enabled:=true 时启动）
        # =========================================================================
        ExecuteProcess(
            cmd=[
                "python3",
                LaunchConfiguration("global_raceline_advisor_script"),
                "--ros-args",
                "-r", "__node:=global_raceline_advisor_node",
                "-p", ["trajectory_csv:=", LaunchConfiguration("global_trajectory_csv")],
                "-p", ["odom_topic:=", LaunchConfiguration("advisor_odom_topic")],
                "-p", "state_topic:=/global_raceline_advisor/state",
                "-p", "reference_topic:=/global_raceline_advisor/reference",
                "-p", "speed_state_topic:=/global_speed_advisor/state",
                "-p", "path_topic:=/global_raceline_advisor/path",
                "-p", ["speed_preview_base_m:=", LaunchConfiguration("speed_advisor_preview_base_m")],
                "-p", ["speed_preview_time_s:=", LaunchConfiguration("speed_advisor_preview_time_s")],
            ],
            output="log",
            condition=IfCondition(LaunchConfiguration("global_raceline_advisor_enabled")),
            additional_env={
                "PYTHONPATH": [
                    EnvironmentVariable("PYTHONPATH", default_value=""),
                    ":/workspace/slash_ws/src/slash_navigation/roboracer_china_2025",
                ],
            },
        ),

        # =========================================================================
        # 进程 4：RViz2 可视化（仅 use_rviz:=true 时启动）
        # =========================================================================
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
