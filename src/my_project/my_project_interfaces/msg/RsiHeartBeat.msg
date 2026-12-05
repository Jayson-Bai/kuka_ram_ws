builtin_interfaces/Time stamp
string ipoc      # KUKA 包中的 IPOC
uint32 seq_used  # 本次心跳周期实际发送的轨迹点序号
int32 tool_id  # 当前工具号
float64 extrude_abs  # seq_used 对应的绝对挤出量(mm)
bool pos_valid       # 本周期 KUKA RSI <Pos> 解析是否有效
float64 pos_x        # 实测 TCP X（mm，基坐标系 {B}）
float64 pos_y        # 实测 TCP Y（mm，基坐标系 {B}）
float64 pos_z        # 实测 TCP Z（mm，基坐标系 {B}）
float64 cmd_x        # 本拍规划指令 X（mm，用于判定 stationary_prime 零位移宏）
float64 cmd_y        # 本拍规划指令 Y（mm）
float64 cmd_z        # 本拍规划指令 Z（mm）
uint8 move_type      # 本拍轨迹段类型（0=TRAVEL, 1=PRINT, 2=TRAVEL_FIT, 3=PRINT_FIT, 4=EVENT）
bool cmd_stationary  # 本周期规划轨迹点位移是否为零（供 uniform_feedforward 使用）
