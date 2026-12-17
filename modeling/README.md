# 原生 Blender 建模

从 [blender.py](blender.py) 读起。`build` 把虚拟物体的 `model.py` 和关节规格转换成分件、URDF、网页和 Blender 场景。`render_part` 让制造阶段的 `design.py` 从原始网格生成独立实体。两者都调用同一个 `build(part)` 用户函数。单位为毫米，装配坐标 Z 向上。

- [sandbox.py](sandbox.py) 检查源码约定、准备临时目录、启动隔离进程并检查输出。macOS 使用 Seatbelt。Windows 通过 [_windows.py](_windows.py) 给每个零件建立独立的低权限 AppContainer 和桌面。未获得系统隔离时拒绝启动。
- [_worker.py](_worker.py) 在 Blender 内逐件执行，提供 `asset(name)` 读取输入。模型只能返回一个网格对象。跨件共享参数写在同一份源代码中。
- [export.py](export.py) 负责 URDF 坐标和单位转换。[_scene.py](_scene.py) 用求值后的独立网格构造 `model.blend`。可编辑的参数和建模过程保存在 Python 源文件中。
- [visualization.py](visualization.py) 与 [preview.html](preview.html) 生成离线关节预览。剖面和碰撞诊断见 [C2](../verification/README.md)。

参见[输入规范](../skills/modeling.md)和[最小模型](../examples/generation/model.py)。

## Windows 开发检查

Windows 使用 [LPAC](https://learn.microsoft.com/en-us/windows/win32/secauthz/implementing-an-appcontainer)，仅为系统库初始化启用 registryRead。任务对象限制为单进程和 150 秒 CPU 时间，启动时同时禁用子进程。每次只向该容器授予暂存目录的读取权限和预建 `result.stl` 的写入权限，进程结束后回收临时配置。建议使用标准安装目录中的 Blender，避免把用户目录的访问权限授予所有应用。

宿主每 50 毫秒检查日志和 STL 大小，超出 32 MiB 时停止任务。Windows 的轮询不能保证写入瞬间不越界。两种平台都在接收网格前检查文件类型、大小、三角形计数和坐标范围。运行 `python -m unittest discover -s test -p test_native.py -v` 可实测文件访问、网络、子进程限制和网格导入导出。
