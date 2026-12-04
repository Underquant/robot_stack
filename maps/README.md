- `factory/`：仿真厂房真值地图（generate_factory.py 生成）
- `map_YYYYmmdd_*/`：`save_map` 导出（pcd + pgm + yaml，同名自动加载）
- `.selected`：App 当前选中的地图名（`rs_app_bridge/map_store.py` 读写）

## 选图规则（`scripts/robot.sh` 的 `resolve_map`）

`PCD` / `MAP_YAML` 留空即自动选图，按顺序取第一个可用的：

1. `PCD` 显式指定（robot.env 或环境变量）——路径写错会直接报错，不静默兜底
2. `maps/.selected` 指向的地图（目录里要有点云）
3. `maps/*/*.pcd` 里 mtime 最新的那张——选中后会写回 `.selected`，App 列表与实际一致
4. 一张图都没有 → **跳过 loc**（不起 relocalization / map_server），其余模块照常启动，
   建图、遥控、App 都能用，不会中止在 `[loc]`

只有 PCD 没有 YAML 时，loc 只跑点云重定位、跳过 map_server（日志会给警告）。
