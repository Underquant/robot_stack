"""sbkit.web.examples —— 可选业务路由示例（库内不默认注册）

这里的模块演示上层工程如何基于 `sbkit` 装配业务路由；`create_app()` 不会 include
它们，需由调用方显式 `register_routers(app, [...])`。
"""
