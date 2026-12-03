HeadTool — Ubuntu 22.04 x86_64 / GLIBC 2.35
八路飞特版；与原普通版使用相同业务源码，保留内置中文字体。

修复：原包 PySide6 6.12.0 在 Python 3.10 上有引用计数缺陷，
频繁刷新反馈文字会导致 none_dealloc: deallocating None 崩溃。
本包固定 PySide6-Essentials / shiboken6 为 6.11.2。

解压后运行 HeadTool，无需安装 Python。
命令行：chmod +x HeadTool && ./HeadTool
在 WSL 的 USB 转接、串口设备接入仍需单独配置。

验证：十万次文字更新、一万次反馈刷新、一万多帧模拟控制发送，
以及打包程序持续运行、中文字体和 GLIBC 2.35 兼容性检查。
构建报告见 build-report.json；真实设备控制请在现场复测。
