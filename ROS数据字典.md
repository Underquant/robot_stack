# 数据字典（ROS 相关表）


共 35 张表，统一 `subei_ros_` 前缀。主键 `Id` 为雪花 ID（bigint），下表不再重复列出公共字段：`Id`、`CreatedTime`、`UpdatedTime`、`CreatedUserId`、`CreatedUserName`、`UpdatedUserId`、`UpdatedUserName`、`IsDeleted`（软删除）。

## 设备与档案

### subei_ros_device　机器人档案

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceNo | string | 设备编号 |
| DeviceName | string | 设备名称 |
| DeviceModel | string | 设备型号 |
| DeviceSn | string | 出厂序列号 |
| FactorySecret | string | 出厂密钥 |
| DeviceToken | string | 设备访问令牌：设备签到后由平台签发并留存于此，日志上报等设备端点凭它鉴权 |
| LastSignTime | DateTime? | 最后签到时间：最近一次成功换取访问令牌的时刻 |
| DeviceType | string | 机器人类型 |
| DeviceTypeId | long? | 设备分类Id |
| DeviceTypeSub | string | 设备标签 |
| ModuleCode | string | 业务模块编码 |
| RobotCategory | string | 机器人类别 |
| DeviceVersion | string | 软件/固件版本 |
| DeviceIp | string | 设备 IP：设备每次签到上报的地址，换网或换机后以最后一次签到为准 |
| PublicIp | string | 公网出口 IP：平台从签到请求取到的设备出口地址 |
| SimIccid | string | SIM 卡号 ICCID：设备签到时上报，换卡即变，属运行态、每次签到刷新 |
| SimOperator | string | SIM 卡运营商：设备上报值原样存 |
| SimSignal | string | SIM 信号强度：设备上报值原样存，平台不做换算 |
| SimTotalTrafficMb | decimal? | SIM 累计流量：设备统计的累计上下行吞吐量，每次签到刷新 |
| OtaEnabled | bool? | 是否开启OTA：设备级开关，列表行内可直接切换 |
| ExpireTime | DateTime? | 服务到期时间：到期后设备**不能作业** |
| LinkDeviceId | long? | 关联平台设备表 Id |
| DeviceStatus | int | 平台在线状态: 0未知 1在线 2离线 |
| RobotMode | string | 运行模式 |
| RobotStatus | string | 运行状态 |
| StatusReason | string | 状态原因 |
| CurrentMapId | long? | 当前地图 Id |
| CurrentMapName | string | 当前地图名称 |
| PosX | decimal? | 当前坐标X |
| PosY | decimal? | 当前坐标Y |
| Yaw | decimal? | 当前朝向 |
| Latitude | decimal? | GPS 纬度：设备签到时上报，属运行态每次签到刷新 |
| Longitude | decimal? | GPS 经度：与纬度成对出现，口径同上 |
| LocationTime | DateTime? | 定位更新时间：最后一次收到有效经纬度的时刻 |
| Soc | int? | 电量百分比 |
| Voltage | decimal? | 电压 |
| Current | decimal? | 电流 |
| Charging | bool? | 是否充电中 |
| LiftState | int? | 升降平台状态: 0停止 1上升 2下降 |
| ErrorLevel | int? | 底盘故障等级 |
| ErrCount | int? | 当前报警数量 |
| TotalMileage | decimal | 累计里程 |
| TotalRuntimeSec | long? | 累计运行时长 |
| LastOnlineTime | DateTime? | 最后上线时间 |
| LastStatusTime | DateTime? | 最后状态上报时间 |
| Status | int | 启用状态: 0正常 1停用 |
| IsDemo | int | 演示设备标记: 0真实设备 1演示设备 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_device_type　机器人设备分类

| 字段 | 类型 | 说明 |
|---|---|---|
| ParentId | long | 父级分类Id |
| TypeName | string | 分类名称 |
| TypeCode | string | 分类编码 |
| RobotCategory | string | 机器人类别 |
| ModuleCode | string | 默认业务模块编码 |
| Icon | string | 分类图标 |
| Sort | int | 排序号 |
| Status | int | 启用状态: 0正常 1停用 |
| AllowOtaUpload | int | 是否允许上传OTA固件包: 0允许 1禁止 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_device_config　设备配置项

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceNo | string | 设备编号 |
| ConfigGroup | string | 配置分组 |
| ConfigGroupName | string | 分组显示名 |
| ConfigKey | string | 配置键 |
| ConfigName | string | 配置显示名 |
| Note | string | 参数说明 |
| Unit | string | 数值单位 |
| ConfigValue | string | 配置值 |
| ConfigType | string | 值类型：机型参数取设备上报的协议枚举 |
| Sort | int? | 组内位次 |
| DefaultValue | string | 默认值 |
| LowerBound | double? | 取值范围下限 |
| UpperBound | double? | 取值范围上限 |
| LastSyncTime | DateTime? | 最后同步时间 |
| Status | int | 启用状态: 0正常 1停用 |
| Remark | string | 备注 |

### subei_ros_device_file　设备上传文件

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| BizType | string | 用途：job_log 作业过程记录 / evidence 证据快照 / snapshot 定时现场图片 / fault_dump 故障包 |
| RefId | string | 业务对象 id：job_log 时为任务号 task_id |
| FileName | string | 原始文件名 |
| Encoding | string | 文件本体编码：当前恒为 gzip |
| RawBytes | long | 解压后原始字节数 |
| GzipBytes | long | gzip 压缩后字节数 |
| LineCount | int | 行数 |
| Sha256 | string | 原始字节的 sha256 |
| StartedAt | DateTime? | 业务起始时刻 |
| EndedAt | DateTime? | 业务结束时刻 |
| StorageMode | string | 落地方式：oss 设备直传对象存储 / proxy 经平台代理上传 |
| OssKey | string | 对象存储 key |
| FileUrl | string | 文件访问地址 |
| LocalUrl | string | 平台本地留底路径 |
| UploadedTime | DateTime | 入库时刻 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

### subei_ros_self_check　设备自检结果

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| Session | string | 本次自检会话 id |
| Source | string | 触发来源：platform 平台 MQTT 触发 / local 设备本地界面 / boot 开机自检 |
| DeviceUid | string | 设备内部标识，回显 / 调试用；平台业务一律以 DeviceNo 为准 |
| CheckTime | DateTime | 本次自检汇总时刻 |
| ElapsedMs | int? | 自检耗时，回显 / 调试用 |
| Simulation | bool | 是否模拟模式结果 |
| Total | int | 检查项总数 |
| PassCount | int | 正常项数 |
| WarnCount | int | 告警项数 |
| FailCount | int | 异常项数 |
| SkipCount | int | 无法判定 / 不适用项数 |
| Level | string | 整体结论：fail / warn / pass / skip |
| ReportVersion | int? | 报文版本：2 = 分析级报文；缺省或 1 = 老报文 |
| StartedAt | DateTime? | 自检开始时刻 |
| FinishedAt | DateTime? | 自检结束时刻 |
| DeviceModel | string | 设备型号：同一 fail 在不同机型上根因不同，归因用 |
| AppVersion | string | 设备当前运行的 App / 固件版本名 |
| Firmware | string | 主控固件版本；无独立固件的机型为空串 |
| Os | string | 操作系统版本 |
| ChassisType | string | 底盘类型标识 |
| CheckerVersion | string | 检查项集与码表版本 |
| Blocking | bool | 是否存在 impact=blocked 的检查项 |
| Signature | string | 故障签名：warn / fail 项按 key 升序拼 key:code |
| ContextJson | string | 运行上下文快照：自检开始时刻的模式 / 任务 / 地图 / |
| Categories | string | 分类结果整表 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

### subei_ros_telemetry　遥测快照

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceNo | string | 设备编号 |
| Ts | DateTime | 采样时间 |
| Soc | int? | 电量百分比 |
| Voltage | decimal? | 电压 |
| Current | decimal? | 电流 |
| Velocity | decimal? | 线速度 |
| Steering | decimal? | 转向角 |
| CpuUsage | decimal? | CPU占用率 |
| MemoryUsage | decimal? | 内存占用率 |
| RobotMode | string | 运行模式 |
| RobotStatus | string | 运行状态 |
| PosX | decimal? | 坐标X |
| PosY | decimal? | 坐标Y |
| Yaw | decimal? | 朝向 |
| LiftState | int? | 升降平台状态: 0停止 1上升 2下降 |
| ErrorLevel | int? | 底盘故障等级 |
| Charging | bool? | 是否充电中 |
| ExtData | string | 模块扩展遥测 |

### subei_ros_alarm　报警记录

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| DeviceName | string | 所属设备名称 |
| AlarmCode | string | 报警编码 |
| AlertId | string | 告警唯一 id：设备生成，一经闭环不得复用，平台以它为幂等键 |
| RecoveredTime | DateTime? | 恢复时间：收到协议 alarms.recovered / alertReport(recovered=true) 的时刻 |
| AlarmName | string | 报警名称/内容 |
| AlarmLevel | int | 报警级别: 1提示 2警告 3错误 4致命 |
| AlarmLevelName | string | 报警级别名称 |
| AlarmCategory | string | 来源模块 |
| AlarmText | string | 详细描述 |
| FirstTime | DateTime | 首次发生时间 |
| LastTime | DateTime | 最近发生时间 |
| OccurCount | int | 发生次数 |
| HandleStatus | int | 处理状态: 0未处理 1已处理 2已忽略 |
| HandleStatusName | string | 处理状态名称 |
| HandleUserId | long? | 处理人Id |
| HandleUserName | string | 处理人名称 |
| HandleTime | DateTime? | 处理时间 |
| HandleRemark | string | 处理备注 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

### subei_ros_log　运行日志

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| LogLevel | string | 日志级别 |
| LogModule | string | 模块名 |
| LogMessage | string | 日志内容 |
| LogTime | DateTime | 日志时间 |
| LogKind | string | 日志类别：operation 操作日志 / error 错误日志 / exception 异常日志 |
| ErrType | string | 异常类型：crash 闪退 / unhandled 未处理异常 / other 其他 |
| LogId | long? | 设备本地自增主键 |
| LogData | string | 结构化补充 |
| MsgId | string | 消息 Id |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

### subei_ros_debug_report　调试脚本结果

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| ReportVersion | int? | 报文版本 |
| ReportId | string | 结果单号，幂等键 |
| MqttRequestId | string | 对应的 MQTT 下发 msg_id，用于把结果与指令记录串起来 |
| Script | string | 脚本 ID |
| ScriptType | string | 脚本类型：bash / python；内置脚本为空 |
| ScriptSha256 | string | 脚本文本摘要，自定义脚本不落正文，只留摘要 |
| ReportStatus | string | 执行结论：success / failed / timeout |
| ExitCode | int? | 脚本退出码 |
| TimedOut | bool | 是否因超时被终止 |
| DurationMs | int? | 执行耗时 |
| StartedAt | DateTime? | 开始时刻 |
| FinishedAt | DateTime? | 结束时刻 |
| Truncated | bool | 输出是否被截断 |
| Stdout | string | 标准输出 |
| Stderr | string | 标准错误 |
| DeviceUid | string | 设备内部标识，回显 / 调试用；平台业务一律以 DeviceNo 为准 |
| RobotType | string | 机型 |
| Firmware | string | 固件版本 |
| HostName | string | 主机名 |
| HostPlatform | string | 主机平台描述 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

## 任务与作业

### subei_ros_task　作业任务

| 字段 | 类型 | 说明 |
|---|---|---|
| TaskNo | string | 任务编号 |
| JobId | string | 设备侧作业会话号 |
| ResultText | string | 任务结果摘要 |
| TaskName | string | 任务名称 |
| DeviceId | long? | 执行设备Id |
| DeviceNo | string | 执行设备编号 |
| DeviceName | string | 执行设备名称 |
| PinnedDeviceNo | string | 计划绑定的固定设备编号（由每日计划带入；任务失败回队后仍只允许该设备接单 |
| AreaId | long? | 作业区域Id |
| AreaName | string | 作业区域名称 |
| ModuleCode | string | 业务模块编码 |
| ExtParams | string | 模块扩展参数 |
| TaskType | int | 任务类型: 1导航到点 2多点巡航 |
| TaskTypeName | string | 任务类型名称 |
| LoopMode | int | 循环模式: 0不循环 1循环 |
| LoopCount | int | 循环次数 |
| MapId | long? | 执行地图Id |
| MapName | string | 执行地图名称 |
| ProjectId | long? | 所属项目Id |
| ProjectName | string | 所属项目名称 |
| DispatchMode | int | 调度方式: 0人工 1自动 |
| DispatchModeName | string | 调度方式名称 |
| Priority | int | 优先级: 0普通 1紧急 |
| AssignTime | DateTime? | 最近一次派单时间 |
| RetryCount | int | 自动派单失败后的重试次数 |
| TaskStatus | int | 任务状态: 0待执行 1执行中 2已完成 3已取消 4失败 |
| TaskStatusName | string | 任务状态名称 |
| PlanStartTime | DateTime? | 计划开始时间 |
| StartTime | DateTime? | 实际开始时间 |
| EndTime | DateTime? | 实际结束时间 |
| Progress | int | 进度百分比 |
| TotalItems | int | 点位数 |
| FinishedItems | int | 已完成点位数 |
| Creator | string | 创建人 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_task_item　任务点位明细

| 字段 | 类型 | 说明 |
|---|---|---|
| TaskId | long? | 所属任务Id |
| Seq | int | 执行序号 |
| PointId | long? | 关联地图点位Id |
| PointName | string | 点位名称 |
| PosX | decimal | 坐标X |
| PosY | decimal | 坐标Y |
| Yaw | decimal | 朝向 |
| ItemStatus | int | 执行状态: 0待执行 1已到达 2已跳过 3失败 |
| ItemStatusName | string | 执行状态名称 |
| ArriveTime | DateTime? | 到达时间 |
| LeaveTime | DateTime? | 离开时间 |
| DurationSec | int? | 停留时长 |
| Remark | string | 备注 |

### subei_ros_task_report　任务上报主表

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| DeviceName | string | 设备名称 |
| RobotName | string | 机型名称 |
| RobotType | string | 机型标识 |
| ModuleCode | string | 业务模块编码 |
| TaskId | string | 任务聚合键：值守填 task_id、研磨填 job_id、采摘填 batch_id、搬运填任务号 |
| TaskName | string | 任务名称 |
| MapName | string | 任务实际执行所用地图的文件标识 |
| MapDisplayName | string | 与 MapName 成对出现的地图显示名；平台台账有显示名时以台账为准 |
| AreasJson | string | 作业区域 / 选区快照：元素 name / kind / points([[x,y]…]) / area_m2 / |
| PlannedPathJson | string | 规划路径：frame / count / total / step_m / truncated / points([[x,y]…]) |
| TrackJson | string | 实际轨迹：frame / count / total / truncated / points([[x,y]…]) |
| TaskStatus | int | 平台侧任务状态: 0待执行 1执行中 2已完成 3已取消 4失败 |
| TaskStatusName | string | 平台侧任务状态名称 |
| DeviceStatus | string | 设备原始状态串: running / success / failed / cancelled / timeout |
| ResultCode | int? | 业务码；开始上报为 null，结束上报 0 表示成功 |
| ResultText | string | 结果一句话摘要 |
| StartedAt | DateTime? | 任务实际开始时刻 |
| EndedAt | DateTime? | 任务实际结束时刻；开始上报恒为 null |
| StepsTotal | int? | 计划步数 |
| StepsDone | int? | 实际完成步数 |
| AbnormalJson | string | 任务级异常清单 |
| ErrorJson | string | 失败时的结构化错误 |
| SentAt | DateTime? | 本次上报时刻 |
| Part | int | 本片序号 |
| Parts | int | 总片数 |
| ReceivedParts | int | 已收齐的片数 |
| ReceivedPartList | string | 已收到的片序号逗号串 |
| ReportState | string | 分片接收状态: partial 未收齐 / complete 已收齐 |
| ReceivedTime | DateTime | 平台接收时刻 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_task_report_step　任务上报明细

| 字段 | 类型 | 说明 |
|---|---|---|
| ReportId | long? | 所属上报主表Id |
| DeviceNo | string | 所属设备编号 |
| TaskId | string | 任务聚合键 |
| Part | int | 所属分片序号，分片上报时按片替换 |
| StepNo | int | 步序 |
| Mode | string | 值守专用执行方式: view 只看 / operate 操作；其余机型为空 |
| StepName | string | 该行名称 |
| StepStatus | string | 明细行状态: pending / running / success / failed / skipped / cancelled |
| ResultText | string | 该行结果摘要 |
| StartedAt | DateTime? | 该行开始时刻 |
| EndedAt | DateTime? | 该行结束时刻 |
| ObservationJson | string | 观测结果；非观测步为空 |
| AbnormalJson | string | 该行异常清单 |
| EvidenceJson | string | 该行证据文件；通道未开通时恒为 [] |
| ExtJson | string | 机型扩展键 |
| Remark | string | 备注 |

### subei_ros_task_report_log　任务上报日志

| 字段 | 类型 | 说明 |
|---|---|---|
| ReportId | long? | 所属上报主表Id |
| DeviceNo | string | 所属设备编号 |
| TaskId | string | 任务聚合键 |
| Part | int | 所属分片序号，分片上报时按片替换 |
| SeqNo | int | 本片内序号 |
| LogTime | DateTime | 日志时刻 |
| StepNo | int | 关联步序；任务级日志为 0 |
| LogName | string | 日志项 / 事件名 |
| LogLevel | string | 日志级别: debug / info / warn / error |
| LogResult | string | 日志结果: success / failure / timeout / skip |
| Reason | string | 失败原因 |
| Detail | string | 扩展详情 |
| MediaUrl | string | 快照 / 附件地址；通道未开通时恒为 null |

### subei_ros_command　指令记录

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| MsgId | string | 消息 Id |
| CmdType | int | 指令类型: 1运动控制 2动作指令 3协议指令 |
| CmdTypeName | string | 指令类型名称 |
| CmdAction | string | 指令动作 |
| CmdPayload | string | 下发内容 JSON |
| SendUserId | long? | 下发人Id |
| SendUserName | string | 下发人名称 |
| SendTime | DateTime | 下发时间 |
| AckTime | DateTime? | 回执时间 |
| SendStatus | int | 下发状态: 0已下发 1成功 2失败 3超时 |
| SendStatusName | string | 下发状态名称 |
| ResultCode | string | 回执结果码 |
| ResultMessage | string | 回执结果描述 |
| CostMs | int? | 耗时 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

## 地图

### subei_ros_map　地图

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| MapName | string | 地图名称 |
| MapKey | string | 机器人侧地图标识 |
| MapType | string | 地图类型 |
| BuildingName | string | 楼栋名称 |
| FloorNo | int? | 楼层号：-1=地下一层(B1)、0=地面层、1=一层(F1)、2=二层(F2)…；为空表示未标注楼层 |
| FloorName | string | 楼层显示名 |
| Resolution | decimal? | 分辨率 |
| Width | int? | 像素宽度 |
| Height | int? | 像素高度 |
| OriginX | decimal? | 原点X |
| OriginY | decimal? | 原点Y |
| OriginYaw | decimal? | 原点朝向 |
| ImageUrl | string | 地图图片地址 |
| MapVersion | string | 版本 |
| PointCount | int | 点位数量 |
| IsCurrent | bool | 是否当前地图 |
| Status | int | 启用状态: 0正常 1停用 |
| DisplayName | string | 显示名 |
| ModifiedTime | DateTime? | 设备侧最后修改时间 |
| AreaCount | int | 区域数量 |
| BoundaryTotal | int | 有效建图边界顶点数 |
| MapFileSize | long? | 设备侧栅格文件字节数 |
| MapSha256 | string | 栅格文件校验和 |
| MapYaml | string | map.yaml 原值 |
| BoundaryClosed | bool | 建图边界是否闭合 |
| BoundaryArea | decimal? | 建图边界面积，平方米 |
| BoundaryPoints | string | 建图边界顶点，[[x,y]…] 的 JSON 原值 |
| ArchiveStatus | int | 存档导出状态: 0未导出 1导出中 2导出成功 3导出失败 |
| ArchiveSession | string | 本次导出的会话号 |
| ArchiveMsgId | string | 本次导出的下发指令 msgId |
| ArchiveSentParts | int | 已成功上传的文件数 |
| ArchiveTotalParts | int | 本次应上传的文件数 |
| ArchivePath | string | 存档目录在服务器上的相对路径 |
| ArchiveFileCount | int | 存档落盘文件数与总字节数 |
| ArchiveSize | long? | 存档落盘总字节数 |
| ArchiveMessage | string | 存档结果描述 |
| ArchiveTime | DateTime? | 存档完成时间 |
| DownloadStatus | int? | 【历史遗留】旧版下发状态 |
| DownloadMsgId | string | 【历史遗留】旧版下发指令 msgId |
| DownloadProgress | int? | 【历史遗留】旧版下载进度百分比 |
| DownloadReceived | long? | 【历史遗留】旧版已接收字节数 |
| DownloadTotal | long? | 【历史遗留】旧版总字节数 |
| DownloadMessage | string | 【历史遗留】旧版下载结果描述 |
| DownloadTime | DateTime? | 【历史遗留】旧版下载完成时间 |
| FilePath | string | 【历史遗留】旧版落盘路径 |
| FileSize | long? | 【历史遗留】旧版文件字节数 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_map_area　地图区域

| 字段 | 类型 | 说明 |
|---|---|---|
| MapId | long? | 所属地图Id |
| MapName | string | 所属地图名称 |
| DeviceNo | string | 所属设备编号 |
| AreaName | string | 区域名称 |
| AreaKind | string | 区域用途: work作业面 / forbid禁行 / slow减速 |
| AreaKindName | string | 区域用途名称 |
| DirectionDeg | decimal? | 走行/扫描方向 |
| VertexCount | int | 顶点数量 |
| PointsJson | string | 顶点原值，[[x,y]…]的 JSON 字符串 |
| Status | int | 启用状态: 0正常 1停用 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_map_point　地图点位

| 字段 | 类型 | 说明 |
|---|---|---|
| MapId | long? | 所属地图Id |
| MapName | string | 所属地图名称 |
| DeviceNo | string | 所属设备编号 |
| PointName | string | 点位名称 |
| PointType | int | 点位类型: 1目标点 2充电桩 3等待点 4禁行点 |
| PointTypeName | string | 点位类型名称 |
| PosX | decimal | 坐标X |
| PosY | decimal | 坐标Y |
| PosZ | decimal? | 高度Z |
| Yaw | decimal | 朝向；协议 point.yaw 为弧度，设备同步落库时换算 |
| Status | int | 启用状态: 0正常 1停用 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

## 项目与调度

### subei_ros_project　作业项目

| 字段 | 类型 | 说明 |
|---|---|---|
| ProjectNo | string | 项目编号 |
| ProjectName | string | 项目名称 |
| ProjectType | int | 项目类型: 1园区 2果园 3大田 4厂区 5其他 |
| ProjectTypeName | string | 项目类型名称 |
| Address | string | 项目地址 |
| Contact | string | 联系人 |
| ContactPhone | string | 联系电话 |
| MapId | long? | 默认作业地图Id |
| MapName | string | 默认作业地图名称 |
| CenterLng | decimal? | 项目中心经度 |
| CenterLat | decimal? | 项目中心纬度 |
| AreaJson | string | 项目区域多边形 JSON：[[[lng,lat],...], ...] |
| AutoDispatch | int | 自动调度开关: 0关闭 1开启 |
| MinSoc | int | 派单最低电量：候选设备电量低于该值不参与派单 |
| MaxRetry | int | 失败重试次数上限：自动派单的任务失败后回队重试，超过该次数不再重试 |
| Status | int | 启用状态: 0正常 1停用 |
| VideoWallInit | int | 视频墙默认带入标记: 0未带入 1已带入（首次打开视频中心时把项目编组设备按顺序自动上墙，只做一次 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_project_device　项目设备编组

| 字段 | 类型 | 说明 |
|---|---|---|
| ProjectId | long | 项目Id |
| ProjectName | string | 项目名称 |
| DeviceId | long | 设备Id |
| DeviceNo | string | 设备编号 |
| DeviceName | string | 设备名称 |
| ModuleCode | string | 业务模块编码 |
| IsPrimary | int | 是否主用设备: 0否 1是 |
| Sort | int | 排序号 |
| Remark | string | 备注 |

### subei_ros_project_plan　项目每日作业计划

| 字段 | 类型 | 说明 |
|---|---|---|
| ProjectId | long | 所属项目Id |
| ProjectName | string | 所属项目名称 |
| PlanName | string | 计划名称 |
| DeviceNo | string | 指定执行设备编号（可空：为空时由调度引擎在项目编组设备里择优派单 |
| DeviceName | string | 指定执行设备名称 |
| MapId | long? | 作业地图Id |
| MapName | string | 作业地图名称 |
| TaskType | int | 任务类型: 1导航到点 2多点巡航 |
| TaskTypeName | string | 任务类型名称 |
| ModuleCode | string | 业务模块编码 |
| LoopMode | int | 循环模式: 0不循环 1循环 |
| LoopCount | int | 循环次数 |
| DailyTime | string | 每天生成时间 |
| Weekdays | string | 执行星期: 1-7 逗号分隔，为空表示每天执行 |
| Priority | int | 任务优先级: 0普通 1紧急 |
| Enabled | int | 启用状态: 0停用 1启用 |
| LastGenerateDate | DateTime? | 最近一次生成任务的日期 |
| LastGenerateTime | DateTime? | 最近一次生成任务的时间 |
| ItemsJson | string | 作业点位清单 JSON：[{pointId,pointName,posX,posY,yaw}] |
| Remark | string | 备注 |

### subei_ros_project_video　项目视频墙

| 字段 | 类型 | 说明 |
|---|---|---|
| ProjectId | long? | 所属项目Id |
| ProjectName | string | 所属项目名称 |
| DeviceId | long | 设备Id |
| DeviceNo | string | 设备编号 |
| DeviceName | string | 设备名称 |
| WallOrder | int | 展示顺序 |
| IsEnabled | int | 是否上墙展示 |
| DeviceStatus | int? | 平台在线状态 |
| Soc | int? | 电量百分比 |
| Voltage | decimal? | 电压 |
| Charging | bool? | 是否充电中 |
| RobotMode | string | 运行模式 |
| RobotStatus | string | 运行状态 |
| ErrCount | int? | 当前报警数量 |
| ModuleCode | string | 业务模块编码 |

### subei_ros_dispatch_log　调度决策日志

| 字段 | 类型 | 说明 |
|---|---|---|
| ProjectId | long | 项目Id |
| ProjectName | string | 项目名称 |
| TaskId | long | 任务Id |
| TaskNo | string | 任务编号 |
| TaskName | string | 任务名称 |
| DeviceId | long? | 设备Id |
| DeviceNo | string | 设备编号 |
| DeviceName | string | 设备名称 |
| MapName | string | 作业地图名称 |
| Action | string | 决策动作: assign派单 retry重试 skip跳过 fail下发失败 release释放 |
| ActionName | string | 决策动作名称 |
| Result | int | 决策结果: 0成功 1失败 |
| ResultName | string | 决策结果名称 |
| Reason | string | 决策原因 / 候选评估说明 |
| CandidateCount | int | 候选设备数量 |
| Soc | int? | 派单时设备电量 |
| MsgId | string | 下发消息Id |

## OTA 与固件

### subei_ros_firmware　机器人固件记录

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceTypeId | long? | 适用设备分类Id |
| DeviceTypeName | string | 适用设备分类名称 |
| DeviceTypeSub | string | 适用设备标签 |
| ModuleCode | string | 业务模块编码 |
| Version | string | 固件版本号 |
| PackageName | string | 升级包名称 |
| PackageUrl | string | 升级包首选地址：平台上传的包为云 OSS 公网直链 |
| PackageLocalUrl | string | 升级包本地兜底地址 |
| PackageSha256 | string | 升级包 SHA-256 |
| PackageSize | long? | 升级包大小 |
| Sha256FileName | string | 随包旁证的 .sha256 文件名 |
| SigFileName | string | 随包旁证的 .sig 文件名 |
| ReleaseNote | string | 发布说明 |
| Status | int | 启用状态: 0启用 1停用 |
| Remark | string | 备注 |

### subei_ros_device_ota　设备OTA升级记录

| 字段 | 类型 | 说明 |
|---|---|---|
| OtaNo | string | 升级单号 |
| DeviceId | long? | 所属设备Id |
| DeviceNo | string | 所属设备编号 |
| DeviceName | string | 设备名称 |
| DeviceTypeId | long? | 设备分类Id |
| DeviceTypeSub | string | 设备标签 |
| ModuleCode | string | 业务模块编码 |
| RobotCategory | string | 机器人类别 |
| MsgId | string | RRPC 消息 Id |
| FromVersion | string | 升级前版本 |
| TargetVersion | string | 目标版本 |
| PackageName | string | 升级包名称 |
| PackageUrl | string | 升级包首选地址：平台上传的包为云 OSS 公网直链 |
| PackageLocalUrl | string | 升级包本地兜底地址 |
| PackageMd5 | string | 升级包 MD5：协议 09 起完整性校验改用 <see cref="PackageSha256"/> |
| PackageSha256 | string | 升级包 SHA-256 |
| PackageSize | long? | 升级包大小 |
| UpgradeStatus | int | 升级状态: 0待下发 1已下发 2下载中 3升级中 4升级成功 5升级失败 6已取消 7待刷写 |
| UpgradeStatusName | string | 升级状态名称 |
| Progress | int | 升级进度 |
| Stage | string | 升级阶段 |
| FwState | string | 升级状态原文 |
| FwStateTime | DateTime? | 升级状态最近变更时刻 |
| FwSession | string | 升级会话 id |
| SourceKind | string | 取包通道：url/ chunked |
| SessionExpiresAt | DateTime? | 会话有效期截止时刻 |
| ResultCode | string | 结果码 |
| ResultMessage | string | 结果描述 |
| SendTime | DateTime? | 下发时间 |
| AckTime | DateTime? | 首次回执时间 |
| EndTime | DateTime? | 结束时间 |
| DurationSec | int? | 耗时 |
| RetryCount | int | 重复下发次数 |
| OperatorName | string | 操作人 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

## 业务模块

### subei_ros_module　机器人业务模块字典

| 字段 | 类型 | 说明 |
|---|---|---|
| ModuleCode | string | 模块编码 |
| ModuleName | string | 模块名称 |
| RobotCategory | string | 机器人类别 |
| DeviceType | string | 适用设备类型文本 |
| Icon | string | 模块图标 |
| RouterPath | string | 前端路由路径 |
| Sort | int | 排序号 |
| Status | int | 启用状态: 0正常 1停用 |
| Capabilities | string | 默认能力编码 |
| Description | string | 模块说明 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_device_capability　机器人设备能力

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long | 设备Id |
| DeviceNo | string | 设备编号 |
| CapabilityCode | string | 能力编码 |
| CapabilityName | string | 能力名称 |
| ParamJson | string | 能力参数 JSON |
| Sort | int | 排序号 |
| Status | int | 启用状态: 0正常 1停用 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_clean_job　清扫作业工单

| 字段 | 类型 | 说明 |
|---|---|---|
| JobNo | string | 作业编号 |
| DeviceId | long | 执行设备Id |
| DeviceNo | string | 执行设备编号 |
| DeviceName | string | 执行设备名称 |
| ModuleCode | string | 业务模块编码 |
| MapId | long? | 作业地图Id |
| MapName | string | 作业地图名称 |
| TaskId | long? | 关联通用作业任务Id |
| JobName | string | 作业名称 |
| JobType | int | 作业类型: 1区域清扫 2定点清扫 3全图清扫 |
| JobTypeName | string | 作业类型名称 |
| JobStatus | int | 作业状态: 0待执行 1执行中 2已完成 3已取消 4失败 |
| JobStatusName | string | 作业状态名称 |
| PlanArea | decimal? | 计划清扫面积 |
| DoneArea | decimal? | 已完成清扫面积 |
| WaterUsed | decimal? | 耗水量 |
| GarbageWeight | decimal? | 垃圾量 |
| BrushRuntimeSec | int? | 刷盘运行时长 |
| VacuumRuntimeSec | int? | 吸尘运行时长 |
| AvgSpeed | decimal? | 平均速度 |
| Progress | int | 作业进度 |
| StartTime | DateTime? | 开始时间 |
| EndTime | DateTime? | 结束时间 |
| DurationSec | int? | 作业时长 |
| OperatorName | string | 操作人 |
| Remark | string | 备注 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| detail_Items | List<SubeiRosCleanJobItem> | 清扫作业明细集合 |

### subei_ros_clean_job_item　清扫作业明细

| 字段 | 类型 | 说明 |
|---|---|---|
| JobId | long | 所属清扫作业Id |
| JobNo | string | 所属清扫作业编号 |
| DeviceNo | string | 执行设备编号 |
| Seq | int | 执行序号 |
| AreaType | int | 区域类型: 1区域 2点位 3路径 |
| AreaTypeName | string | 区域类型名称 |
| AreaName | string | 区域/点位名称 |
| MapPointId | long? | 关联地图点位Id |
| PointName | string | 地图点位名称 |
| PlanArea | decimal? | 计划清扫面积 |
| DoneArea | decimal? | 已完成清扫面积 |
| PassCount | int | 清扫遍数 |
| ItemStatus | int | 执行状态: 0待执行 1已清扫 2已跳过 3失败 |
| ItemStatusName | string | 执行状态名称 |
| StartTime | DateTime? | 开始时间 |
| EndTime | DateTime? | 结束时间 |
| Remark | string | 备注 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

### subei_ros_clean_metric　清扫产出指标

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceId | long | 设备Id |
| DeviceNo | string | 设备编号 |
| DeviceName | string | 设备名称 |
| StatDate | DateTime | 统计日期 |
| StatType | int | 统计类型: 1按日 2按班次 |
| JobCount | int | 作业数 |
| TotalArea | decimal | 累计清扫面积 |
| TotalWater | decimal | 累计耗水量 |
| TotalGarbage | decimal | 累计垃圾量 |
| TotalDurationSec | int? | 累计作业时长 |
| JobCountFinished | int? | 已完成作业数 |
| FaultCount | int? | 失败作业数 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| Remark | string | 备注 |

### subei_ros_guard_host　值守主机台账

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceNo | string | 所属机器人设备编号 |
| HostNo | string | 主机档案编号 |
| HostName | string | 主机名称 |
| Location | string | 安装位置描述 |
| BrandId | string | 品牌按键清单 id |
| BrandModel | string | 品牌型号 |
| Sn | string | 主机序列号 |
| Ip | string | 主机 IP |
| Port | int? | 主机端口 |
| Firmware | string | 主机固件版本 |
| LearnStatus | string | 主机级按键学习状态：not_learned / learning / learned |
| ButtonTotal | int | 启用键总数 |
| LearnedTotal | int | 已学习可操作键数 |
| OnlineStatus | string | 主机状态：normal 正常 / abnormal 异常 / deleted 已删除 |
| PointMap | string | 绑定的巡检测点所在地图名 |
| PointId | long? | 绑定的地图标点Id |
| PointX | decimal? | 巡检点 X 坐标 |
| PointY | decimal? | 巡检点 Y 坐标 |
| PointYaw | decimal? | 巡检点朝向 |
| HostUpdatedTime | DateTime? | 档案最后更新时间 |
| Remark | string | 备注 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |
| detail_Buttons | List<SubeiRosGuardHostButton> | 按键明细集合 |

### subei_ros_guard_host_button　值守主机按键明细

| 字段 | 类型 | 说明 |
|---|---|---|
| DeviceNo | string | 所属机器人设备编号 |
| HostNo | string | 所属主机档案编号 |
| ButtonId | long | 按键行主键：由稳定键构成，固件字典升级不得改变；平台不透明引用，仅用于整表替换时行级对齐 |
| FuncKey | string | 功能键语义键 |
| ButtonName | string | 按键名称 |
| Enabled | bool | 是否可操作：false 置灰 |
| LearnStatus | string | 行级学习状态：not_learned / learning / learned |
| PressX | decimal? | 按压位置 X |
| PressY | decimal? | 按压位置 Y |
| PressZ | decimal? | 按压位置 Z |
| PressJoints | string | 示教关节角 |
| PressForce | decimal? | 学习标定力度 |
| PressHoldMs | int? | 按住时长 |
| ClickMode | string | 点击方式：press / press_hold / press_with_password / multi_step / rotate_ke |
| PasswordSet | bool | 该键是否已设保护性操作密码 |
| ReplacedTime | DateTime? | 本次整表替换的采样时刻 |
| Remark | string | 备注 |
| CompanyId | long | 所属公司ID |
| CompanyName | string | 所属公司名称 |
| Company1Id | long | 一级代理商ID |
| Company1Name | string | 一级代理商名称 |
| Company2Id | long | 二级经销商ID |
| Company2Name | string | 二级经销商名称 |
| Company8Id_Brand | long | 品牌商ID |
| Company8Name_Brand | string | 品牌商名称 |
| CompanySiteId | long | 所属站点ID |
| CompanySiteName | string | 所属站点名称 |

## 广告与偏好

### subei_ros_ad_manifest　待机广告清单

| 字段 | 类型 | 说明 |
|---|---|---|
| Revision | string | 内容版本号 |
| Enabled | bool | 轮播总开关：false 只关轮播、保留 items |
| IntervalMs | int | 单张展示时长，允许 1000 ~ 60000 |
| ReplacedAt | DateTime? | 本次内容替换时刻，仅回显 / 调试用 |
| Status | int | 启用状态: 0正常 1停用 |
| Remark | string | 备注 |

### subei_ros_ad_item　待机广告条目

| 字段 | 类型 | 说明 |
|---|---|---|
| ManifestId | long | 所属清单Id |
| Url | string | 图片地址：必须是 HTTPS 的绝对地址，设备原样使用 |
| Title | string | 展示 / 调试标注，可选 |
| Sort | int | 轮播顺序 |
| Status | int | 启用状态: 0正常 1停用 |
| Remark | string | 备注 |

### subei_ros_biz_user_setting　用户级偏好设置

| 字段 | 类型 | 说明 |
|---|---|---|
| UserId | long | 登录账号Id |
| ProjectId | long | 所属项目Id |
| SettingCode | string | 设置项编码 |
| SettingValue | string | 设置值 |
