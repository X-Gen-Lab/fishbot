# FishBot 维护约定

- 始终使用简体中文回复，提交标题用英文 Conventional Commits。先检查 Git 状态并保留用户工作。只有 fishbot-chassis 是产品工程。
- 阅读 README、docs/architecture.md、docs/safety.md 和 docs/verification.md。按依赖图单向引用，纯算法用 C99，公共头可独立由 C99 和 C++17 消费。不要引入平台解析器、通用 HAL 或备用仿真实现。
- 静态对象 s_，公开函数 fb_module_action，类型 fb_xxx_t，常量 FB_，文件及变量名 snake_case。头文件有保护宏与 C 链接，使用反斜线 Doxygen 说明单位、并发、所有权、输入及失败。UTF-8、LF、四空格、80 列、附着花括号、指针靠类型。用仓库格式配置和 tools/check.py 验证。静态对象含函数内静态存储，私有函数用 snake_case，SDK 入口 app_main 保留原名。保护宏使用 FISHBOT_文件名大写_H。命名检查覆盖产品源码和私有、公开头文件，不对 SDK 或模拟 SDK 的必需符号改名。
- 不手写生成物。板级变动同步配置、独立依据和负例。控制热路径禁用分配、总线、日志、无限等待。SDK 错误逐项处理，保留首故障、关断历史和未释放资源。
- 真实固件保持 Observe、commissioned=false。禁止操作实物、授权入口及签收旁路。不得将软件关断当成物理证据。
- 验收从相同 Git 提交独立重建。不得删测试、放松阈值、静默接受视觉漂移或隐瞒失败。检查 Host、Mock、SIL、目标工件及 CI，交付记录留在仓外。不得提交缓存、凭据、日志、生成文件和固件。
