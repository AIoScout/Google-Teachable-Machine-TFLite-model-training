# UI Simplify 核实与实施计划

分支：`feat/ui-simplify`（superproject），`AItraining` 指向 `a09f3d3`。
对象：`AIoScout_UI_Shell.html`（约 16,790 行单文件）+ `AItraining/desktop_launcher.py` + `AItraining/record_controller.py`。
日期：2026-12-28。

## 一、用户反馈逐条核实

### 窗口与首页

| 反馈 | 核实结果 |
| --- | --- |
| 支持全屏、修复拖拽缩卡顿 | 部分属实。Workspace 已支持原生全屏（`desktop_launcher.py:747` `enter_workspace_window`、`:829` `toggle_fullscreen`），Launcher 是 frameless 小窗，无全屏。窗口边缘缩放是自写 JS 拖拽实现（`desktop_launcher.py:950` 附近），不是原生 resize，卡顿/glitch 大概率出在这里，需要实测后决定改原生 resize 还是修 JS |
| 合并 New 与 Open 入口 | 属实。New 在 Launcher 主界面（`AIoScout_UI_Shell.html:3062`），Open 只在 FILE 菜单，新建流程里没有 Open 入口 |
| 新建项目选类型 | 已存在，不用做。Image Classifier / Character OCR / Car License 三类可选，创建页还有 Change type（`:4592`） |

### 新手友好与设置精简

| 反馈 | 核实结果 |
| --- | --- |
| 减少文字量、降低信息密度 | 属实。整页桌面 IDE 风格，mono 小字、术语多（Dataset Audit、Telemetry、OOD、ROI 等） |
| 精简初始配置 | 属实。全局设置 + 项目设置两个大面板（`:11102` 起），外加顶部工具栏常驻高级项 |
| 简化 camera source / input size / RGB-gray | 属实。顶部工具栏常驻 input size 选择（`:3208`）、颜色通道（`:4810`）、输入源切换（`:4730`，一个开关同时控制 Collect 和 Preview）。儿童不需要看到，应给默认值并收纳 |

### 数据采集与样本处理

| 反馈 | 核实结果 |
| --- | --- |
| 强化样本处理页返回采集页按钮 | 属实。Edit 页只有顶部阶段 tab 和右下一个 `→` 小箭头（`:3406`），没有明确的 Back to Collect |
| 点击样本照片进入处理页 | 已存在，保留（`:6364` recent-thumb、`:6743` gallery item） |
| 原始照片与 processed preview 对照 | 已存在，保留（`:3313` Original Sample + Crop Area、`:6661` inspector 同款） |

### 参数说明与教程

| 反馈 | 核实结果 |
| --- | --- |
| 右侧参数面板补 hover 说明 | 部分属实。Confidence、ROI HUD 有 `data-tooltip`，但 dark/light cutoff 只有 `aria-label` 没有 hover 说明（`:3564-3578`），Edit inspector 的 ROI 模式切换（`:6712`）也没有 |
| 上下文相关帮助 | 属实。教程是静态通用五步（`:11777` 起），没有按参数/页面定位的帮助 |
| 更具体的操作指引 | 属实，同上 |

### 阶段流转与训练配置

| 反馈 | 核实结果 |
| --- | --- |
| Apply to class 后引导进入下一阶段 | 属实。`:3405-3406` 只有 Apply 按钮和小箭头，保存 toast 之后没有任何下一步引导 |
| Dataset Audit / Telemetry 页面用途不清 | 属实。Dataset Audit = 每类样本均衡图 + 每类最少 20 样本提示，点击行跳 Edit（`:7217-7273`）；Telemetry = 训练运行状态文本（`:3464`），和 ESP 设备连接无关。两个名字都需要换成人话，或合并简化 |
| Recommendation 弹窗重复已有文本 | 属实。`:16451` 只输出 "Recommended for N samples · batch X · Y epochs"，与表单已有值重复，没有可执行建议 |
| 训练前检查类别数量 | 部分属实。真实训练入口 `startRun` 有 <2 类检查（`:16612`），但只是文字提示，没有一键回 Collect 补类别的按钮；样本数不足也只在 Audit 里视觉提示 |
| 训练进度条卡住 | 待复现。真实路径靠 `/train/status` 轮询（`:16523-16570`）。注意文件里有两套训练实现：约 `:7480-7560` 是纯前端假模拟（setInterval 造进度和准确率），`:16600` 起才是真后端版。旧代码残留可能是状态不同步的根源之一 |
| 训练完成仍提示 no model yet | 用户复现路径：点 Train Embedded Model 后长时间无反应，点 Cancel / Retrain 再点一次，结果立刻出现。说明训练很可能早已在后端完成，是前端状态没刷新。链路：`finishRun` → `bridge().applyTrainResult` → `project.trained = true`（`:15586`），Preview tab 文案由 `updateNav`（`:5044`）控制，需逐步确认 |

### 训练结果、筛选与导出

| 反馈 | 核实结果 |
| --- | --- |
| 清晰展示训练结果 | 部分已存在。有准确率、loss、模型大小、延迟、混淆矩阵（`:16652-16666`），但展示太工程化，需要儿童化 |
| image confidence filters | 已存在。Minimum Confidence 滑块 + 拒绝原因说明（`:3583`、`:8136-8140`），保留并简化文案 |
| 导出模型并部署到车 | 部分属实。Export Model 只生成文件（`:3627-3631`），没有"部署到车"的后续动作 |

### Block Coding 集成

属实，当前是断的。新 UI 没有任何 Block Coding 入口；`a09f3d3` 的 `record_controller.py` 没有 `/blockcoding-export`（那条路由只存在于本地 `merge/koil-mac-new-engineer` 分支）。Electron 壳里有导出后自动打开 AI Eye 的逻辑（aioscout-desktop `245ead8`），但 direct UI 跑在 pywebview 里，走不到那条路。

## 二、总体判断

这个 shell 是两代代码叠加：旧的纯前端模拟版 + 新的后端驱动版。做减法不能顺手重写整个文件，风险太大。策略定为：

1. 以新后端版为准，加一层"儿童模式"（默认开），用 CSS 隐藏 + 导航简化 + 少量 JS 引导实现，不删 Koil 原始代码，方便以后继续合 upstream。
2. 状态同步类 bug（进度条、no model yet）单独修，和 UI 隐藏分开提交。
3. 不改 Koil 的 `design.md`，本文件是我们的工作文档。

## 三、实施计划

### 阶段 1：bare minimum 儿童 UI（纯前端层）

- 主导航简化为 Collect → Train → Export 三步，Edit 降级为"点样本照片进入的处理视图"，不是独立阶段；Preview 并入 Export。
- Launcher：New / Open 合并为一个入口，保留大卡片类型选择和 Recent 列表。
- 隐藏：原生菜单、⌘K、快捷键层、全局/项目设置页、备份管理、诊断导出、数据集导出、混淆矩阵/曲线图、训练 console、输入尺寸/通道/输入源切换（给默认值 webcam + 160×160 + RGB）。
- Edit 视图：加明显的"← 返回采集"按钮；Apply to Class 后出现大按钮"下一步：去训练 →"；dark/light cutoff、ROI 补 hover 说明。
- Train：只留 Train 按钮、进度、准确率、样本不足提示；类别 <2 或样本不足时给"去添加类别"直达按钮；Recommendation 弹窗改成一句话建议 + "应用推荐值"。
- 教程重写为儿童步骤，并支持从参数 hover 进入对应教程段。
- Dataset Audit 改名"每类照片够不够"，Telemetry 改名"训练状态"。

### 阶段 2：bug 修复（需要复现确认）

- 训练进度条卡住：复现后查 `/train/status` 轮询与 `patch.running` 状态机。
- 训练后 no model yet：打通 `finishRun` → `applyTrainResultPayload` → `updateNav` / Preview 刷新整条链。
- 窗口缩放 glitch：实测 JS drag resize，必要时换原生 resize。
- 清理旧模拟训练代码路径，避免两套状态互相干扰。

### 阶段 3：导出与集成

- Export 页保留实时预览、confidence 滑块、Export Model、文件列表。
- 新增"导出后打开 Block Coding"：把 `/blockcoding-export` 路由合入当前 submodule（或让 superproject 指回 `merge/koil-mac-new-engineer` 的指针 `2354837`，但它基于旧 merge，需要评估），前端 Export 完成后调起。这是用户之前在旧 training app 里自己做的集成，Koil 从未 merge 过，所以新 UI 里丢了。
- Image filters（dark/light cutoff、minimum confidence 等）本质是要通过 serial 发给小车的超参。导出到 Block Coding 时必须把这些 filter 值一起带进 block coding 项目，用户烧录代码时随固件上传，不让用户手动 serial send。
- "部署到车"依赖固件侧能力，先打通 Block Coding，部署单独立项。

### 阶段 4：验证

- 无窗口 controller + headless Chrome 走完整流程：新建 → 采集 → 处理 → 训练 → 导出。
- 真实 pywebview 窗口启动确认。
- 后端测试按既有 baseline 跑，忽略已知的 8 个环境失败。

## 四、暂不做的事

- 不重写 shell 整体架构，不换框架。
- 不删 Koil 原始功能代码，只做儿童模式隐藏。
- 不动 superproject `main`，所有改动留在 `feat/ui-simplify`。

## 五、进度记录

### 2026-12-28 阶段 1 第一版完成

儿童模式实现为 `AIoScout_UI_Shell.html` 末尾的独立层（style + script，闭包，不碰 Koil 原逻辑）：

- `body.kids` 默认开，`localStorage["aioscout.kidsMode"]` 持久化，左下角有 Kids mode 开关可切回完整 UI。
- 高级元素统一加 `.kids-advanced` class，仅 `body.kids` 下 `display:none`，切回即恢复。
- 底部导航：隐藏 02 EDIT tab，03 TRAIN 改标 02 TRAIN，04 PREVIEW 改标 03 EXPORT（页面本身不变）。
- Launcher 类型选择页右上新增 Open existing project…（点击转发到 `#btnOpen`）。
- Edit 页头部新增 ← Back to Collect，右下箭头换成 Next: Train → 大按钮；Apply to Class 后该按钮脉动 6 秒。
- Train 页隐藏参数/混淆矩阵/曲线/console/tensor shape/audit head，Dataset Audit 改标 Photos per Class，Telemetry 改标 Training Result；audit note 通过 MutationObserver 改成儿童文案；类别不足时 flash 里追加 Add photos → 直达按钮。
- Preview/Export 页隐藏 HUD、stage chips、导出路径和文件列表、Uncertainty/Min Size/Max Size fader，只留 Dark/Light/Min Conf。
- 教程弹窗在儿童模式下替换为 4 步儿童版（Collect / Train / Try it & Export / Confidence slider）。
- 给 Preview 的 Dark/Light fader 和 Edit 的 ROI seg 补了缺失的 data-tooltip（上游 Min Conf 已有）。

已用无窗口 RecordController + headless Chrome 验证：Launcher → 新建 image 项目 → Collect/Edit/Train/Export 各页渲染正常，console/page errors = 0，模式切换恢复正确。

未做：真实样本的采集→处理→训练→导出全流程（需要样本图片和训练时间），真实 pywebview 窗口复测，以及阶段 2 的 bug 修复。

### 2026-12-29 阶段 1 第二版（按用户反馈调整）

- 隐藏的设置改为可折叠：顶部工具栏、Collect、Edit、Train、Export 各有一个 Advanced ▾ 折叠按钮，展开即恢复该页的高级控件，收起回到儿童版。实现为 `.kids-open` + 记录每个元素原始 display 的 `--kids-display`，动态渲染的区域（如 Edit 的 `.inspector-roi`）用 body class 控制。
- Train 页再减：KPI 只留 Validation Accuracy，loss / model size / latency 收进 Advanced；单栏 KPI 布局。
- Edit 页再减：Pixel & ROI Readout、X1/Y1/X2/Y2 坐标、class filter pills 收进 Advanced。
- 全页字体和间距放大：阶段 tab 15px、面板标题 15px、KPI 数字 26px、正文/按钮 12–14px、主要按钮加高。注意 Koil 很多样式是 `#pageTrain ...` 这类 id 作用域，覆盖时必须带同样的 id 前缀，否则会被比下去。
- 踩坑：Koil 的 `edMountEditPage()` 会 clone 整个 #pageEdit 替换（`AIoScout_UI_Shell.html:15453` 附近），train patch 的 `bindOnce()` 也 clone 按钮，直接 addEventListener 的监听会丢。儿童层所有按钮统一走 document 级事件委托（`delegated` Map）。
- 验证：headless Chrome 全流程重跑，各折叠展开/收起、Back to Collect、模式切换均正常，console 零报错。
- 测试目录从 /tmp 挪到 `$TMPDIR/aioscout-kids-test`（/tmp 被系统清过一次）。

### 2026-12-29 阶段 2 第一轮：训练状态链加固 + 启动最大化

复现结论：本机真实训练（2 类 × 24 张 160px 图片，80 epochs）后端只需 3-4 秒，用户日志里的几次训练也都是 3-4 秒（`logs/aioscout.log` 的 TRAIN TIMING）。所以"长时间没反应"不是训练慢，而是前端状态链在特定时序下不刷新。本机基础训练、页面切换、cancel → retrain 路径都未能复现卡死，因此对整条链做了防御性修复，等用户在真实场景复验：

- `startRun`：`/train/start` POST 发出前先 `startPolling()`，不再等 POST 返回才开始刷新；新增 `patch.submitting` 标记，提交期间忽略上一轮运行的终态，避免把旧结果当新结果。
- `pollStatus`：后端 running=1 而前端 running=false 时自动 resync；后端空闲而前端还以为在跑时释放 Train 按钮，不再卡 "Stop / Cancel Run"。
- 训练页重新可见时（MutationObserver）无条件 `startPolling()` 重新同步，不再只在 `patch.running` 时恢复。
- `stopRun`：cancel 响应后总是 `pollStatus()`，不再只在 cancelling=0 时刷新，覆盖"取消的同时训练刚好完成"。
- 回归验证：retrain、cancel 后立即 retrain、页面切换，进度与 Preview 状态均正确。

窗口：`desktop_launcher.py` 的 `_on_loaded` 增加 `window.maximize()`，启动即占满桌面（原来 Launcher 固定 1040×680）。进入项目走原生全屏的逻辑不变，回首页仍恢复紧凑窗口。真实 pywebview 窗口启动、退出正常；最大化的视觉效果因无屏幕录制权限未亲眼确认，等用户看。改动在 submodule 新分支 `feat/ui-simplify`（`b4e9744`，基于 `a09f3d3`）。

### 2026-12-29 布局修复（用户截图反馈）

- Preview 的 Output & Verdict 类别行没有左右 padding：`.output-rows` 加 `padding:10px 14px` + 行间距。
- 工具栏 Advanced 展开后换行内容与页面重叠：`.hw-toolbar` 原始是 `flex:0 0 56px` 定高，只改 height 没用，必须 `flex:0 0 auto`，展开时自然撑高成两行。
- Advanced 按钮点击后大小跳变：`.kids-disclosure` 固定 `min-width:104px` + `white-space:nowrap`；Edit 页脚 Next 和 Advanced 按钮统一 34px 高。
- 顺带发现静态 Edit 页的 ROI 坐标是 `.ed-roi-grid`（动态版是 `.inspector-roi`），两个选择器都永久隐藏。

### 2026-12-29 Advanced 按钮位置固定

用户反馈：展开后 Advanced 按钮跑到第二行，收起要移动鼠标。处理：

- 工具栏：高级控件移入独立的第二行容器 `#kidsToolbarRow`（`flex:0 0 100%;order:99`），按钮固定在右上角不动。收起时按逆序插回原位（正序恢复会因 nextSibling 引用还没归位而报错）。
- Train：Advanced 移到 Photos per Class 标题行右侧（`.tr-left .tr-head`），面板内容怎么伸缩按钮都不动。
- Export：`.export-path`/`.export-files` 展开时移到按钮下方，按钮位置不变。
- Collect：Advanced `margin-left:auto` 固定在子标题右侧。
- 通用机制：`addDisclosure` 支持 `movableSelectors`（展开时移到按钮后/专用行，收起逆序恢复）+ `row` 容器。
- 验证：headless Chrome 里开关各 Advanced，按钮 getBoundingClientRect 前后完全一致，DOM 恢复正常，无报错。

### 2026-12-29 阶段 1 第三版（按用户反馈调整）

- Edit 的 ROI XY 坐标（`.inspector-roi`）在儿童模式彻底隐藏，Advanced 也不恢复；Auto/Manual 切换和照片上的拖拽标定框保留。
- Train 右侧新增 #kidsResult 结果块：未训练显示操作指引，训练中显示百分比，训练完成显示 🎉 + 大号准确率 + Test it with the camera → 按钮；整个右侧面板纵向撑满，结果居中，消除大片空白。KPI grid（accuracy/loss/size/latency）整体收进 Advanced，避免和结果块重复。数据来自全局 `window.AIoScoutTrainPatch.state`，800ms 轮询。
- "Add / retake photos" 按钮放到 Photos per Class 列表正下方，操作靠近内容。
- Collect 的摄像头预览区 `flex:1` 撑高，capture bar 加高到 48px；Export 的 filters 和 export 按钮收拢排列，fader 加高到 150px。
- 验证：headless Chrome 重跑（含模拟 trained 状态的渲染），唯一报错是 headless 环境没有摄像头导致的 `/live/mjpeg` 404，与改动无关。

### 2026-12-29 Dark/Light 自动切换阈值视图

问题：Preview 默认 ROI 视图是灰度裁剪图，dark/light 调了画面不变。后端 `_preview_stage_image_b64`（`record_controller.py:2055` 附近）证实：`view_roi=1` 返回 `processed_image_b64`（裁剪灰度图），`view_roi=0` 才返回全帧阈值处理图。

处理：儿童模式下，dark/light 滑杆或数字框的 input 事件自动把 ROI HUD 切到全帧阈值视图（`[data-hud="roi"]` 点成 off，同时确保 Original Color 为 off）。只在 ROI 开着的时候切一次，不会来回跳。Dark/Light 的 hover 说明里也写明了会自动切换。验证：headless Chrome 里 dispatch input，ROI `aria-pressed` 从 true 变 false 且只切换一次。真实摄像头下的画面效果待真实模型复测。

### 2026-12-29 Design Guideline v2 皮肤试用

按 `design-guideline/DESIGN-v2.md` 新增独立皮肤层（`<style id="aioscout-v2-skin-css">` + 末尾 script），作用在 `html.v2-skin` / `body.v2-skin` 上：

- 色板换成 v2 token：paper `#fbfbf9`、lav2 `#efeef8`、lav `#d9d8ee`、purple `#5b5ba8`（hover `purple-d` `#47478c`）、`line` `#e3e2ec` ring、文字 `ink` / `mute`；`--primary` 从黑改紫，去掉所有黑底按钮/黑边框填充。
- 字体嵌入 preview-v2.html 里的 Lil Grotesk variable woff2（约 127KB base64），离线可用；mono 标签统一改成 Lil Grotesk（数值等宽对齐需求低）。
- 圆角：上游第 110 行有 `*{border-radius:0!important}`，v2 层用 `html.v2-skin *` 默认 `12px !important` + 更高优先级具体圆角覆盖（卡片 20–24px、按钮 14px、胶囊 999px），全出血容器显式归 0。
- 覆盖范围：Launcher 首页（Logo 紫色 mark、lav2 intro 卡、New/Open 大卡带文字标签、Recent 白卡）、新建类型选择页、Workspace 工具栏和底部 tab、Collect 整页，并顺带统一 Train 结果卡和 Export 面板圆角与主按钮。
- 开关：左下角 `v2 style: ON/OFF`（存 `localStorage["aioscout.v2Skin"]`，默认开），关闭后完整还原原皮肤；与 Kids mode 独立。

预览截图存放在未跟踪目录 `.preview-shots/`（v2-final-launcher、v2-final-collect、v2-03-type、v2-05-train、v2-07-edit、v2-08-export），不上传 git。

### 2026-12-29 v2 扁平化调整（去掉描边/阴影/左侧色条）

用户反馈不喜欢细 outline、left outline label、白底下方只露一条边的阴影，以及部分间距不齐。新增 `<style id="aioscout-v2-flat-css">` 覆盖层：

- `html.v2-skin *` 全局清零 border 四边宽度、box-shadow、text-shadow、outline（含伪元素），只留键盘 focus 的背景色提示。
- 层次全靠底色块：页面底色 `#efeef8`（lav2），卡片 `#ffffff`（圆角 20–24px），卡片内嵌块和次级按钮用 `#efeef8`，hover 用 `#d9d8ee`（lav）。选中态统一紫色实心 `#5b5ba8` + 白字。
- segmented（Auto/Manual ROI、Raw/Processed）改浅紫轨道 + 紫色活动胶囊；badge/tag 去边框改浅紫胶囊；左侧 3px 色条列表项改圆角底色块；滑杆 thumb/fill 从橙色改紫。
- 间距统一：Launcher 左右面板 28px 外边距 / 20px 卡片间距，Collect 20px 边距 + 20px 卡片间距 + 卡片内 20px padding；左侧导航改独立白色卡片。
- 修掉 Edit 底部 `Apply to Class` 被挤成 "to" 两字的小条问题（flex min-width + wrap 调整），左下角调试开关避开底部文字。

### 2026-12-29 v2 间距与结构第三轮修复

- 首页 Recent Projects：卡片标题栏原来用 lav2 底色，和页面背景融为一体，现在整张卡（含标题）统一纯白，与浅紫页面底自然分层。
- 首页顶部多余的 NEW / OPEN 标签行（`.action-labels`）在 v2 下隐藏；左上关闭 × 改成对齐的白色圆角图标按钮。
- Edit 三栏间距：栏间距实际由 `.ed-workbench`（中间主区 + 右侧 `.ed-inspector`）控制，之前只给 `.ed-layout` 设了 gap，导致中间和右侧贴合。现在 `.ed-layout` 和 `.ed-workbench` 都设 16px gap，三栏统一为白色圆角卡片（实测间距 16px）。
- 搜索框图标拼接：`label.global-settings-search` 和 `label.subhead-filter` 统一整块为 `#efeef8` 圆角胶囊（高 40px），内部 icon 和 input 透明背景、8px 间距，不再出现两个底色拼接的输入框。
- 命令面板（command search）：容器 padding 12px，搜索头部浅紫圆角块，列表用 flex column + 4px gap、每项 min-height 46px + padding 10px 14px + 12px 圆角，去掉 3px 左边条，高亮改浅紫底色；mono 字体统一成 Lil Grotesk。
- 设置弹窗内部：左侧导航改浅紫圆角面板 + 白色活动项，设置行改成 `#fbfbf9` 圆角块 + 12px 间距；`hr` 分割线隐藏。

### 2026-12-29 v2 第四轮：非 Kids 面板、列表间距与滑杆统一

- 非 Kids / Advanced 面板补 v2：Training Parameters 卡片（输入框浅紫胶囊、label 非大写 Lil Grotesk、Advanced Parameters 软按钮、Recommendation 浅紫卡）、KPI 四块独立浅底圆角 tile（数字紫色 800 粗体）、混淆矩阵从 1px 网格改为 4px 间距的圆角色块（对角命中实心紫白字，非命中浅紫，错误中紫，标题句首大写，轴标签去底色块）、Accuracy/Loss 曲线卡片（紫/淡紫线，浅紫网格）、console 改浅紫底非 mono 文字块、Preview 非 Kids HUD 和 source 切换改胶囊。
- Edit 左侧类别列表：`edit-toc-list` 加 `padding: 8px 12px` 和纵向 `gap: 6px`，每行 `padding: 11px 12px` + 12px 圆角（实测左右各 12px、行间距 6px）。
- Train 类别行：`tr-bal-row` padding 改 `10px 12px`、`tr-audit` padding 10px + gap 6px + 浅底圆角（实测行左右各 10px、行间距 6px）。
- 横向 range（除 `.fader-range` 外）统一：8px 浅紫轨道 + 20px 紫色圆钮带 3px 白内环，hover 深紫；`.fader-range` 排除以免破坏竖向滑杆的旋转透明拖拽层。
- 竖向 fader：bank 改 `auto-fit` 列网格（3 根或 6 根都均匀铺满整行），细圆轨道 10px + 紫色 fill + 20px 紫色圆钮（用 `translateY(6px)` 补偿上游 JS 硬编码的 `bottom: calc(x% - 4px)`）。
- 修复 CSS 优先级坑：ID 选择器（如 `html.v2-skin #pagePreview .pv-fader { display:flex !important }`）会压过无 ID 的 `body.kids .kids-advanced { display:none !important }`，导致 Kids 模式额外 fader 被显示。补 `html.v2-skin body.kids #workspaceView .kids-advanced:not(.kids-open) { display: none !important }`（ID 权重高于单 ID 规则），实测 Kids 显示 3 根、展开 Advanced 显示 6 根、收起回 3 根。
