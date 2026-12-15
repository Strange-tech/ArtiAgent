# ArtiAgent 测试模型

从 [07 双关节阅读灯](blender14/07/) 或 [剪叉升降台](scissor-lift/) 开始。下载整个仓库后，在 Blender 中打开对应目录的 `model.blend`。要重跑 ArtiAgent，使用同目录的 `model.urdf`，保留相邻文件的相对位置。

| 实验组 | 数量 | 保留内容 |
| --- | ---: | --- |
| [Blender 14](blender14/) | 14 | 论文主图的原始虚拟输入，包括抽屉、阅读灯和翻盖名片盒 |
| [机构 24](mechanisms24/) | 24 | 受限生成实验的输入，包含 11 件多轴机构及 3 件固定连接 |
| [剪叉升降台](scissor-lift/) | 1 | 双层闭环模型、手轮驱动协议和联动预览 |
| [早期输入](other/) | 32 | 台灯、肘关节、翻盖盒、测试件及早期变体 |
| [弹性卡扣](snap/) | 3 份任务 | 05、18、25 各自的协议。25 沿用 18 的原始几何 |
| [实体结果](physical/) | 60 组 | 191 个 STL，含原生 Codex 对照、修订方案和试片 |
| [外部数据恢复](external/) | 10 + 4 | Articraft 和 FunCADBench 的来源、校验值与离线转换工具 |

71 份自建虚拟输入按输入摘要去重，包含同一物体的不同版本。[index.json](index.json) 列出名称、目录、输入摘要与关节类型。实体结果按实验方案计数，各行可能涉及同一个物体。仓库只保留模型、必要的任务文件及复用说明，不含本地会话和打印机配置缓存。

## 在 Blender 里调关节

使用 Blender 5.2 LTS 验证。打开 `model.blend`，选中 `CONTROL`，在「对象属性 → 自定义属性」里调整带 `_deg` 或 `_mm` 的参数，归零可恢复输入姿态。球铰、万向节等按轴顺序列出参数。连续旋转关节的滑条展示一圈。固定连接没有活动滑条，实际压入与解锁须按操作协议另测。

剪叉台保留原联动文件。按空格播放，或选中 `CONTROL / Lift`，勾选 `Manual` 后调节 `Span_mm`。早期实验的升降台只显示独立虚拟坐标，请用 [正式联动版](scissor-lift/model.blend) 查看耦合运动。

Blender 14 和剪叉台还保留了去除本机路径的 `original.blend` 网格存档。其余可调副本依据 URDF 和多轴定义从装配姿态生成。编辑 Blender 文件不会自动改变 URDF。预览表达的是规定运动，不能据此推断实体传动、装配、切片或实物性能。

## 换机复用

在仓库根目录执行。第一条只需要 Python 标准库，第二条使用已安装项目依赖的环境。

```sh
python test_models/verify.py
python main.py prepare test_models/blender14/07/model.urdf --work outputs/reading-lamp-input
```

对其他物体替换 URDF 路径，并为每次实验单独指定工作目录。后续步骤见 [运行指南](../generation/README.md)。有 `contract.json` 的目录保存对应实验的任务约束，复测时按需加载。剪叉台的 `mechanisms.json` 对应原闭环驱动协议。单独的实体 STL 目录不含旧验证报告，不能直接当作完整的 C2 构建目录。

`joints.json` 记录 ArtiAgent 装配坐标系下的关节轴、位置和范围。原始 URDF 使用米和弧度，ArtiAgent 使用毫米和弧度。多轴输入由 URDF 的 `artiagent_motion_spec` 引用同目录 `motion.json`。仅按标准 URDF 读入时，多轴关节可能显示为固定连接。直接使用项目的 `prepare` 会读取该文件。

## 按编号查找

| 编号 | Blender 14 | 机构 24 |
| --- | --- | --- |
| 01 | [旅行翻盖瓶](blender14/01/) | [双联相框](mechanisms24/01/) |
| 02 | [刻度旋钮](blender14/02/) | [折叠旅行梳](mechanisms24/02/) |
| 03 | [俯仰小风扇](blender14/03/) | [翻折行李牌](mechanisms24/03/) |
| 04 | [三辐手轮](blender14/04/) | [锁紧式角尺](mechanisms24/04/) |
| 05 | [折叠手机支架](blender14/05/) | [摇头兔公仔](mechanisms24/05/) |
| 06 | [桌面收纳抽屉](blender14/06/) | [运动相机云台](mechanisms24/06/) |
| 07 | [双关节阅读灯](blender14/07/) | [桌面梳妆镜](mechanisms24/07/) |
| 08 | [星芒随身镜](blender14/08/) | [穿线小台灯](mechanisms24/08/) |
| 09 | [桌面卷带轮](blender14/09/) | [万向套筒扳手](mechanisms24/09/) |
| 10 | [滑盖水彩盘](blender14/10/) | [桌面麦克风](mechanisms24/10/) |
| 11 | [弧形刻度指针](blender14/11/) | [三轴经纬球](mechanisms24/11/) |
| 12 | [翻盖名片盒](blender14/12/) | [十六档模式旋钮](mechanisms24/12/) |
| 13 | [直线标尺游标](blender14/13/) | [定角折叠规](mechanisms24/13/) |
| 14 | [桌面线轴](blender14/14/) | [棘轮收线器](mechanisms24/14/) |
| 15 |   | [柔顺拇指摇杆](mechanisms24/15/) |
| 16 |   | [折纸露营灯](mechanisms24/16/) |
| 17 |   | [风琴吹尘器](mechanisms24/17/) |
| 18 |   | [背包织带按扣](mechanisms24/18/) |
| 19 |   | [燕尾量规](mechanisms24/19/) |
| 20 |   | [转角首饰架](mechanisms24/20/) |
| 21 |   | [磁吸小物盒](mechanisms24/21/) |
| 22 |   | [微距对焦架](mechanisms24/22/) |
| 23 |   | [升降风向标](mechanisms24/23/) |
| 24 |   | [样品平面对位台](mechanisms24/24/) |
