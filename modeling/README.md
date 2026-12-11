# 原生 Blender 建模

从 [blender.py](blender.py) 读起。`build` 把虚拟物体的 `model.py` 和关节规格转换成分件、URDF、网页和 Blender 场景。`render_part` 让制造阶段的 `design.py` 从原始网格生成独立实体。两者都调用同一个 `build(part)` 用户函数。单位为毫米，装配坐标 Z 向上。

- [sandbox.py](sandbox.py) 检查源码约定、准备临时目录、启动 macOS 隔离进程并检查输出。缺少系统隔离时拒绝启动。
- [_worker.py](_worker.py) 在 Blender 内逐件执行，提供 `asset(name)` 读取输入。模型只能返回一个网格对象。跨件共享参数写在同一份源代码中。
- [export.py](export.py) 负责 URDF 坐标和单位转换。[_scene.py](_scene.py) 用求值后的独立网格构造 `model.blend`。可编辑的参数和建模过程保存在 Python 源文件中。
- [visualization.py](visualization.py) 与 [preview.html](preview.html) 生成离线关节预览。剖面和碰撞诊断见 [C2](../verification/README.md)。

参见[输入规范](../skills/modeling.md)和[最小模型](../examples/generation/model.py)。
