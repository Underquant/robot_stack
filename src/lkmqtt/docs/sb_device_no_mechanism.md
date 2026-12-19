# sb 项目设备号（device_no）读取机制说明

> 来源：`subei_2026_ros2_lk` 项目 / `subei_sbkit-0.2.22` 库反编译梳理。
> 用途：记录 sb 是如何确定「我是哪台车」的，供 lkmqtt 后续对齐参考（当前 lkmqtt 尚未实现，仅用环境变量 + 硬编码默认值）。

---

## 一、一句话结论

设备号是 **15 位数字、前缀 `90`** 的唯一编号，读取走**三级优先级链**，权威来源是平台远程下发的 `config.yaml`，兜底是硬件指纹自动派生。

```python
# sbkit/ros/config.py 第 147 行（核心）
DEVICE_NO = get_config("device_no", "", "ROBOT_DEVICE_NO") or generate_device_no()
```

---

## 二、三级优先级链

| 优先级 | 来源 | 说明 |
|---|---|---|
| ① 最高 | `config.yaml` 的 `device_no:` 键 | 权威来源。平台通过 `configWrite` 指令远程下发，写回文件落盘。出厂为空。 |
| ② 次之 | 环境变量 `ROBOT_DEVICE_NO` | `get_config` 第三参数。设了就覆盖。 |
| ③ 兜底 | `generate_device_no()` 硬件指纹派生 | ① ② 都为空时触发，按 machine-id 等硬件信息自动生成，结果稳定。 |

### 关键逻辑

- `get_config("device_no", "", "ROBOT_DEVICE_NO")` 返回空串时，`or` 短路触发 `generate_device_no()` 兜底。
- `get_config` 内部优先级：**环境变量 > config.yaml 键 > 默认值**（需看 `config_utils` 具体实现，但顺序如此）。

---

## 三、编号格式与生成规则

格式：**`90` + 13 位数字 = 15 位**（例：`901234567890123`）。

`generate_device_no()`（`sbkit/commonIot/device_no.py`）步骤：

1. **采集硬件指纹** `_collect_hardware_fingerprint()`：
   - `sys={系统类型}`、`node={主机名}`、`rel={内核版本}`
   - Linux：`uuid={/etc/machine-id 或 /var/lib/dbus/machine-id}`
   - Windows：`uuid={MachineGUID 注册表}`（兜底 PowerShell 查 UUID）
   - macOS：`uuid={IOPlatformUUID}`
   - 后备：首张非环回网卡 MAC 地址
   - 全空时 `fallback={os.urandom(8).hex()}`
   - 最终拼成 `a|b|c` 字符串

2. **派生 13 位数字** `_derive_13_digit_number(fingerprint)`：
   - SHA-256 哈希指纹 → 取前 8 字节 → 解析为 64 位无符号整数
   - 取模 `10^13` → 左补零到 13 位

3. **拼前缀**：`device_no = "90" + 13位`

4. **缓存**：写入 `data/.device_no` 文件，下次启动直接读缓存（避免重复计算）。

> 同一台硬件上每次运行结果一致（同一 machine-id → 同一哈希 → 同一编号）。

---

## 四、动态热切换（平台下发）

- `configWrite` 指令下发新 `device_no` → `sbkit/ros/config.py` 的 `set_device_no()` 写回 `config.yaml`。
- 编号改变后需**按新编号重连 MQTT**（编号是 MQTT 主题前缀 `/sys/{device_no}/…` 和 Client ID 组成段）。
- `set_device_no()` 同时刷新模块常量 `DEVICE_NO` 和主题前缀 `MQTT_TOPIC_PREFIX = f"robot/{DEVICE_NO}"`。

---

## 五、与 lkmqtt 现状对比

| 维度 | sb 项目 | lkmqtt（当前） |
|---|---|---|
| 权威来源 | `config.yaml` 的 `device_no` 键（平台下发） | 环境变量 `DEVICE_NO`，默认硬编码 `900770477761100` |
| 兜底 | 硬件指纹派生（90+13位哈希），自动生成 | 无兜底 |
| 动态下发 | `configWrite` 改值 + 热切换重连 | 无 |
| 落盘 | `set_device_no` 写回 config.yaml | 无 |
| 主题前缀联动 | `MQTT_TOPIC_PREFIX` 随编号刷新 | `protocol.DEVICE_NO` 静态 |

---

## 六、后续对齐建议（待实现，先记录）

1. `protocol.py` 增加三级读取链：`config.yaml device_no` → `DEVICE_NO` 环境变量 → 硬件指纹兜底。
2. 新增 `generate_device_no()`（照抄 sb 算法：machine-id SHA-256 前 8 字节 → mod 10^13 → `90` 前缀）。
3. 编号缓存到 `data/.device_no`，同一硬件结果稳定。
4. 需要 `configWrite` 指令处理时，支持改值后按新编号重连 MQTT。
