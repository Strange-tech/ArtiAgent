# 恢复外部测试输入

这里仅保存来源、校验值和转换脚本。先按原发布方的使用条款取得文件，然后在 ArtiAgent 仓库根目录运行下列命令。脚本全程离线，输出目录必须是新目录。生成的输入保留在本地的 `outputs/`，供 `python main.py prepare` 使用。

## Articraft 的 10 个模型

从 [camvsl/Articraft-10K](https://huggingface.co/datasets/camvsl/Articraft-10K/tree/main) 取得 [manifest.json](manifest.json) 中 `articraft.archives[].file` 列出的 10 个同名压缩包，放在 `assets/Articraft-10K/`。在已有这组数据的电脑上，可直接复制这 10 个文件。按文件名和 SHA-256 匹配，避免因列表顺序变化而取错样本。

```sh
python test_models/external/restore.py articraft assets/Articraft-10K outputs/external/articraft
```

此步骤仅用 Python 3.9 及以上版本的标准库。每个样本会恢复到自己的 `rec_*/` 目录，包含原始 `model.urdf` 及其引用的 OBJ。闪光灯使用 URDF 基本几何体，无需 OBJ。

## FunCADBench 的 4 个派生输入

使用 [FunCADBench 榜单的 Muse Wonder 1.0 High / Cursor 提交](https://github.com/thegenlab/fun-CAD-bench-leaderboard/releases/tag/submission-202612_muse-wonder-1.0-high_cursor)。把[原提交压缩包](https://github.com/thegenlab/fun-CAD-bench-leaderboard/releases/download/submission-202612_muse-wonder-1.0-high_cursor/202612_muse-wonder-1.0-high_cursor_submission.tar.gz)放在 `assets/`。在已安装 ArtiAgent 依赖的环境中，额外安装 CadQuery 后运行。

```sh
python -m pip install cadquery==2.8.0
python test_models/external/restore.py funcad assets/202612_muse-wonder-1.0-high_cursor_submission.tar.gz outputs/external/funcad
python main.py prepare outputs/external/funcad/BM01/model.urdf --work outputs/external/toolbox
```

| 输出目录 | 提交中的位置 | 输入 | 目标 |
| --- | --- | --- | --- |
| BM01 | task-01 | 工具箱 | 行程与限位 |
| BM45 | task-27 | 铰链门 | 行程覆盖 |
| BM47 | task-28 | 翻转镜 | 行程覆盖 |
| BM49 | task-29 | 折叠挂钩 | 行程覆盖 |

脚本从原 STEP 提取两个主体，移除指定连接结构，保留关节轴、锚点和目标行程。每个目录包含 `model.urdf` 和两份 STL。它们用于测试 ArtiAgent 的虚拟关节输入，未复现榜单的动力学评测。

两组数据都校验原压缩包与输出文件。FunCADBench 另校验原 STEP。跨平台的几何内核和网格导出版本可能影响 STL 字节顺序，校验不一致时脚本会停止。原实验使用 Python 3.12、CadQuery 2.8.0、NumPy 2.5.4 和 trimesh 5.1.1。
