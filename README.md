# Robot Motion Editor

Robot Motion Editor 是一个基于浏览器的机器人动作查看、编辑和导出工具。它使用 Three.js 显示机器人 URDF/XML 模型，并提供 2D 曲线编辑器，用来逐帧修改关节角、根节点位置、根节点姿态，也支持关键帧插值、平滑、左右关节镜像、部件 IK 锁定和整机位姿调整。

## 功能概览

- 3D 机器人预览：加载 `static/` 目录下的 `.urdf` 或 `.xml` 机器人模型，并实时播放当前动作帧。
- 动作文件导入：支持 `.npz`、`.csv`、`.pkl`、`.pickle` 动作文件。
- 曲线编辑：可以编辑关节角、Base X/Y/Z、Roll/Pitch/Yaw 曲线。
- 多通道编辑：按住 Ctrl/Cmd 点击多个通道，可以同时编辑多个关节或曲线。
- 关键帧工作流：支持添加/删除关键帧、只显示关键帧、关键帧之间插值、关键帧范围平滑、跳转到上一个/下一个关键帧。
- 3D 交互编辑：可以双击机器人可动部件选择 IK 目标，使用 gizmo 拖动，或按住 Ctrl 直接拖动部件。
- 部件锁定：可以锁定手、脚等末端部件，让编辑其它部位时尽量保持该部件世界位姿。
- 整机变换：支持移动或旋转整个机器人根节点。
- 原格式导出：导出时尽量保持原始文件格式和字段结构，CSV 会保持原来的四元数顺序。

## 技术栈

- 前端：HTML5、JavaScript ES Modules
- 3D 引擎：Three.js
- 机器人加载器：urdf-loader
- 后端：Python Flask，用于解析和保存动作文件
- 数据处理：NumPy、pickle

## 项目结构

```text
robot-motion-editor/
├── app.py                  # Flask 后端：文件上传、解析、保存、机器人文件列表
├── templates/
│   └── index.html          # 主编辑器页面和前端交互逻辑
├── static/
│   ├── agibot_x2/          # AgiBot X2 模型、URDF/XML、网格文件
│   ├── gp02_v3/            # GP02-V3 模型、URDF/XML、网格文件
│   └── unitree_g1/         # Unitree G1 模型、URDF、网格文件
├── motiondata/             # 示例或本地动作数据
└── README.md
```

## 安装与启动

### 1. 准备环境

需要安装 Python 3.8 或更高版本。

推荐使用 conda 创建独立环境，避免依赖污染系统 Python：

```bash
conda create -n robot-motion-editor python=3.10
conda activate robot-motion-editor
pip install flask numpy
```

如果不使用 conda，也可以直接在当前 Python 环境中安装依赖：

```bash
pip install flask numpy
```

前端依赖 Three.js 和 urdf-loader 会通过浏览器从 unpkg 加载，因此运行页面时需要能访问对应 CDN。

### 2. 准备机器人模型

把机器人模型文件放到 `static/` 目录下。模型可以是 `.urdf` 或 `.xml`，网格文件需要和模型文件中的路径对应。

例如：

```text
static/
└── my_robot/
    ├── robot.urdf
    └── meshes/
        ├── base_link.STL
        └── ...
```

如果 URDF 中使用类似 `package://meshes/...` 的路径，请确保实际网格路径能被 `static/` 目录下的文件匹配到。

### 3. 启动应用

```bash
python app.py
```

然后在浏览器打开：

```text
http://127.0.0.1:5000
```

## 基本使用流程

1. 在左侧 `Robot file` 下拉框选择机器人模型。
2. 点击 `1. Load Robot` 加载机器人。
3. 如果要导入 CSV，先在 `CSV Quaternion Order` 中选择四元数顺序；不确定时保持 `Auto`。
4. 点击文件选择框，导入 `.npz`、`.csv`、`.pkl` 或 `.pickle` 动作文件。
5. 在右侧 `Channels` 里选择要编辑的 Base 或关节通道。
6. 在底部曲线编辑器中拖动曲线点，或使用关键帧按钮、平滑按钮、插值按钮进行编辑。
7. 在 3D 视图中双击部件，或在右侧 `Parts` 列表选择部件，进行 IK、锁定、整机移动等操作。
8. 点击底部左侧的 `Download Motion ...` 按钮导出修改后的动作文件。

## 左侧按钮和控件说明

### 机器人与动作加载

- `Robot file` 下拉框：选择 `static/` 目录下检测到的 `.urdf` 或 `.xml` 机器人模型。
- `1. Load Robot`：加载当前选择的机器人模型。加载后会刷新 3D 视图、关节映射和可选部件列表。
- 文件选择框：上传动作文件。支持 `.npz`、`.csv`、`.pkl`、`.pickle`。
- `CSV Quaternion Order`：
  - `Auto`：根据当前机器人和动作列数自动判断 CSV 四元数顺序。
  - `xyzw`：CSV 中四元数列按 `[x, y, z, w]` 解析。
  - `wxyz`：CSV 中四元数列按 `[w, x, y, z]` 解析。

### 撤销和平滑

- `Undo`：撤销最近一次编辑。支持曲线拖动、键盘调整、关键帧操作、IK/锁定相关编辑等已入栈操作。
- `Smooth Current Curve`：对当前激活曲线做全局滑动平均平滑。适合快速降低整条曲线噪声。
- `Smooth Key Range`：围绕当前关键帧，对前一个关键帧到后一个关键帧之间的非关键帧做局部平滑。当前帧必须是关键帧，并且前后都要有关键帧。

### 帧编辑

- `Start frame` / `End frame`：设置帧编辑范围。留空时默认使用当前帧；输入范围为闭区间。
- `Target frames`：设置重采样后的目标帧数。目标帧数表示替换后的范围长度，必须大于等于 2。
- `Resample Frames`：把指定范围压缩或扩展到目标帧数，例如把 20 帧变成 30 帧或 15 帧。首尾姿态保持不变，中间帧自动插值。
- `Delete Frames`：删除当前帧或指定范围内的帧，并缩短动作。至少会保留 1 帧。
- `Copy Frames`：复制当前帧或指定范围内的帧，并插入到该范围之后。后续帧、关键帧和锁定部件姿态会自动后移。
- 帧编辑操作会进入撤销栈，可以用 `Undo` 恢复。

### 关键帧编辑

- `Toggle Keyframe`：在当前帧为当前选中的通道添加或删除关键帧。多选通道时会同时作用于所有选中通道。
- `Interpolate Keys`：在当前帧所在的相邻关键帧区间内插值。位置和关节通道使用当前选择的插值模式；旋转通道使用四元数球面插值。
- `Align After Key`：以当前关键帧的值为锚点，把当前帧之后、下一个关键帧之前的曲线整体平移，使当前关键帧后面的第一帧与当前关键帧对齐。适合消除关键帧后的突跳。
- `Mirror L/R Range`：把选中的左/右关节通道，在当前关键帧区间内镜像到另一侧对应关节。需要选中带 `left_` 或 `right_` 对应关系的关节，并且该通道当前帧附近有可用关键帧区间。
- `Delete All Keyframes`：删除所有 Base 和关节通道上的关键帧。该操作会进入撤销栈，可以用 `Undo` 恢复。
- `Prev Key`：跳转到当前通道的上一个关键帧。
- `Next Key`：跳转到当前通道的下一个关键帧。
- `Show Only Keyframes`：底部曲线编辑器只显示关键帧和当前帧，便于集中编辑关键姿态。
- `Interpolation`：
  - `Linear`：关键帧之间使用线性插值。
  - `Catmull-Rom`：关键帧之间使用 Catmull-Rom 曲线插值，过渡更平滑。

### 导出

- `Download Motion NPZ / CSV / PKL`：导出当前编辑后的动作文件。按钮文字会根据导入格式自动变化。导出时会复用原始文件名，并尽量保持原始字段和数据类型。

## 右侧按钮和控件说明

### Parts 部件区

- `Parts` 列表：显示可用于 IK 或整机编辑的可动部件。点击列表项可以选择部件；锁定的部件会有高亮状态。
- `Lock Part`：锁定当前选中的部件在当前帧的世界位姿。之后编辑其它部件或播放到相关帧时，求解器会尝试保持锁定部件不动。常用于固定脚底、手部等末端。
- `Unlock Part`：解除当前选中部件的锁定。如果没有选中部件，会解除最近或当前可处理的锁定状态。
- `Target frame` 输入框：设置 `Fix XYZ Range` / `Fix XYZ Back` 的目标帧。往后固定时目标帧必须大于当前帧；往前固定时目标帧必须小于当前帧。
- `Fix XYZ Back`：把当前选中部件在当前帧的世界 XYZ 位置固定到之前一段帧范围。工具会通过调整 Base 位置，让该部件在 `Target frame` 到 `当前帧 - 1` 之间尽量保持相同世界位置。
- `Fix XYZ Range`：把当前选中部件在当前帧的世界 XYZ 位置固定到后续一段帧范围。工具会通过调整 Base 位置，让该部件在 `当前帧 + 1` 到 `Target frame` 之间尽量保持相同世界位置。适合处理脚底滑动。
- `Move Robot`：进入整机平移模式，显示 3D gizmo，用来移动机器人根节点位置。
- `Rotate Robot`：进入整机旋转模式，显示 3D gizmo，用来以机器人根节点为圆心旋转根节点姿态。
- `Extend Move Range`：点击 `Move Robot` 后会记录当前帧整机位置；平移完成后，把“记录位置到修改后位置”的平移增量应用到 `当前帧 + 1` 到 `Target frame`。
- `Extend Rot Range`：在当前帧用 `Rotate Robot` 旋转后，把这次整机旋转增量延续应用到 `当前帧 + 1` 到 `End frame`。后续 Base 位置会围绕当前帧根节点一起旋转，Base 姿态也会叠加同样的旋转。

### Channels 通道区

- `Base Position`：
  - `Base X`：编辑根节点世界 X 坐标。
  - `Base Y`：编辑根节点世界 Y 坐标。
  - `Base Z`：编辑根节点世界 Z 坐标。
- `Base Rotation`：
  - `Roll`：编辑根节点 Roll。
  - `Pitch`：编辑根节点 Pitch。
  - `Yaw`：编辑根节点 Yaw。
- `Joints`：编辑每个关节的角度。关节名称来自动作文件的 `joint_names`，如果文件没有提供，会根据机器人类型、URDF 或关节数量推断。
- `Select All Base + Joints`：一次选中 Base 位置、Base 旋转和所有关节通道，便于批量添加关键帧、插值或平滑。
- 多选通道：按住 Ctrl/Cmd 点击多个通道，可以同时选中。多选后，关键帧、插值、平滑、键盘上下调整等操作会作用于所有选中通道。

## 底部曲线编辑器

- 曲线画布：显示当前通道的数值曲线。横轴是帧号，纵轴是通道值。
- 鼠标拖动曲线点：修改对应帧的通道值，并实时更新 3D 机器人姿态。
- `Play/Scrub` 滑条：拖动滑条切换当前帧，3D 视图和曲线编辑器会同步刷新。
- `Play` / `Pause`：按当前 FPS 从当前帧开始播放动作，播放到最后一帧自动停止；如果当前已经在最后一帧，会从第 0 帧重新播放。
- `FPS`：设置播放帧率，默认 30。
- `Frame`：显示当前帧号。
- `Value`：显示当前通道在当前帧的数值。

## 3D 视图操作

- 鼠标拖拽空白区域：旋转观察视角。
- 鼠标滚轮：缩放观察距离。
- 双击可动部件：选择该部件作为 IK 编辑目标，并显示 gizmo。
- 拖动 gizmo：移动或旋转选中部件。编辑末端部件时，会通过 IK 修改相关关节和根节点。
- 按住 Ctrl 并拖动部件：不使用 gizmo，直接拖动当前部件位置。
- 选中部件后按 `G`：切换为平移模式。
- 选中部件后按 `R`：切换为旋转模式。

## 快捷键

- `←` / `→`：逐帧后退或前进。
- `↑` / `↓`：持续增大或减小当前选中关节通道的值；多选关节时会一起调整。
- `Ctrl/Cmd + Z`：撤销。
- `K`：切换当前帧关键帧。
- `Shift + K`：切换只显示关键帧模式。
- `,`：跳转到上一个关键帧。
- `.`：跳转到下一个关键帧。
- `I`：执行关键帧插值。
- `A`：执行 `Align After Key`。
- `G`：选中 3D 部件后切换到平移 gizmo。
- `R`：选中 3D 部件后切换到旋转 gizmo。

## 支持的数据格式

### NPZ

推荐字段：

- `joint_pos`：形状为 `(num_frames, num_joints)`，每帧的关节角。
- `base_pos_w`：形状为 `(num_frames, 3)`，根节点世界位置 `[x, y, z]`。
- `base_quat_w`：形状为 `(num_frames, 4)`，根节点世界姿态四元数 `[w, x, y, z]`。
- `joint_names`：关节名称列表，需要和 URDF 中的关节名匹配。
- `framerate`：动作帧率。缺省时按 30 FPS 处理。

也支持重定向数据中常见的兼容字段：

- `dof_pos`：等价于 `joint_pos`。
- `root_pos`：等价于 `base_pos_w`。
- `root_rot`：根节点姿态，按 `[x, y, z, w]` 读取并转换到编辑器内部的 `[w, x, y, z]`。
- `fps`：等价于 `framerate`。

### PKL / Pickle

PKL 文件需要是字典或类似字典的对象。支持的字段和 NPZ 相同。导出时会尽量保持原始字典结构、字段名和数据类型。

### CSV

CSV 每一行是一帧，列顺序为：

```text
base_x, base_y, base_z, quat_0, quat_1, quat_2, quat_3, joint_0, joint_1, ...
```

四元数顺序由 `CSV Quaternion Order` 决定：

- `xyzw` 表示四元数列是 `[x, y, z, w]`。
- `wxyz` 表示四元数列是 `[w, x, y, z]`。
- `Auto` 会根据当前机器人自动推断；X2 和 GP02-V3 常用 `xyzw`。

CSV 文件没有关节名时，编辑器会根据当前机器人和关节数量自动推断；如果无法推断，会使用 `joint_0`、`joint_1` 这样的默认名称。

## 注意事项

- 请先加载机器人，再上传动作文件。动作文件上传时会根据当前机器人推断关节名和 CSV 四元数顺序。
- 如果动作关节数量和当前 URDF 的可动关节数量不一致，Base 运动仍可预览，但关节动画可能无法完全匹配。
- `Mirror L/R Range` 依赖关节名中的 `left_` / `right_` 命名规则。
- `Lock Part`、`Fix XYZ Range`、`Fix XYZ Back` 和 3D IK 编辑是近似求解，复杂姿态或关节限制较强时可能无法完全达到目标。
- 当前应用的上传会话保存在后端内存中。如果重启 Flask 服务，需要重新上传原始动作文件后才能导出。
