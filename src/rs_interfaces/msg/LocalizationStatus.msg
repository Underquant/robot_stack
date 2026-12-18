std_msgs/Header header
string state              # INITIALIZING / TRACKING / DEAD_RECKONING / LOST
bool ready                 # 等价于 /localization/ready，一起发只是方便 App 一次拿全
float32 confidence         # 0~100，定位置信度，换算规则见下方说明
float32 overlap            # 0~1，最近一次点云配准的重叠率（原始值，供诊断用）
string source               # kiss_matcher_init / gicp_tracking / dead_reckoning / none

# confidence 换算规则（relocalization.cpp 的 publish_confidence()）：
#   TRACKING   : confidence = 90 + clamp((overlap - min_overlap) / (1 - min_overlap), 0, 1) * 10
#                即 overlap 刚达到 min_overlap（刚好通过验证）时 = 90%，overlap = 1.0 时 = 100%。
#                不会显示 100% 之外或 90% 以下的数字——“100%置信度”在设计上就不存在，
#                只要在 TRACKING 状态，产品层面展示 90~100 的区间即可。
#   DEAD_RECKONING : confidence = 对 TRACKING 最后一次的 confidence 做随递推时间线性衰减，
#                    衰减到 dead_reckoning.confidence_decay_s 时置信度降到 60（不达 LOST 的 0，
#                    因为 LIO 仍可用，只是精度下降，用于 App 做"定位降级"提示）。
#                    注意：DR 不再有 60s/15m 超时；只要 FAST-LIO 里程计在刷新就一直递推。
#   INITIALIZING / LOST : confidence = 0。
