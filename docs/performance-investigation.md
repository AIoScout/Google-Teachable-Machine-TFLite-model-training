# Performance / 打包体积调查

日期：2026-12-29。范围：AItraining 训练后端（PyInstaller）、AIoScout_UI_Shell 前端、aioscout-desktop（Electron）、mixly_lite block coding。

## 一、打包体积（最大头）

当前 desktop sidecar 实测：
- `resources/training/TFLiteTraining` ≈ 1.6GB
- `resources/mixly` ≈ 583MB
- arduino-cli / Arduino15-seed 本机未拉取，未计入

### mixly sidecar：约 275MB 可直接省掉

`resources/mixly/.arduino-user/hardware/esp32_mannual/esp32p4/`（共 493MB）里：

| 内容 | 大小 | 判断 |
| --- | --- | --- |
| `tools/esp32-arduino-libs/esp32p4.bak_20260522_204123` | 232MB | 2026-05-22 的备份目录，和 `esp32p4`（194MB）完全重复，纯垃圾，必须排除 |
| `tools/ide-debug` | 12MB | 调试工具，发布不需要 |
| `tools/get.exe`、`espota.exe`、`gen_esp32part.exe`、`gen_insights_package.exe` | 约 24MB | Windows 可执行文件，mac 包不需要（Win 包反向同理） |
| `docs`、`tests`、`idf_component_examples` | 约 7MB | 文档和示例，运行不需要 |
| `tools/esp32-arduino-libs/esp32p4` | 194MB | 需要保留：ESP32-P4 预编译库，烧录固件要用 |

注意：`prepare-sidecars.sh` 的拷贝规则需要加 `*.bak_*` 等排除，否则下次构建又带回来。

### training sidecar：约 285MB 可直接省，约 380MB 待决策

| 内容 | 大小 | 判断 |
| --- | --- | --- |
| `tensorflow/include` | 270MB | C++ 头文件，只在编译 TF 扩展时需要，运行时完全用不到，可以安全排除 |
| `PyObjCTest` | 15MB | pyobjc 自测代码，排除 |
| `clang`（libclang） | 81MB | 待验证运行时是否需要，大概率可排除，需打包后实测训练+预览 |
| Streamlit 全家桶（pyarrow 128 + pandas 50 + streamlit 34 + pydeck 23 + altair 等） | 约 250–300MB | 新 UI 已经是默认，Streamlit 只剩 `--legacy-ui` 回退。决定退役后这块全省，`streamlit_drawable_canvas` 也一起走 |
| `cv2` | 121MB | 摄像头必需，保留 |
| `libtensorflow_cc.2.dylib` | 672MB | Keras 训练必需，不能删。UPX 在 mac 上已禁用（会坏 dylib），`strip` 有签名风险，不建议动 |

### 估算

- 保守（只做安全项）：mixly 275 + training 285 ≈ 省 560MB。
- 加上退役 Streamlit 和 clang：再省约 380MB。
- DMG 体积大致从 2.2GB 量级降到 1.6GB，进一步能到 1.2–1.3GB。

## 二、运行时速度

现状比预想健康：

- TensorFlow 在 `record_controller.py` 里是函数内 lazy import（`:510`、`:9587`），启动窗口不背 TF 的导入成本。训练在 worker 线程里，真实小数据集只需 3-4 秒。
- Koil 已做过预览/直播性能优化：增量预处理缓存、live 帧只解码一次、compact JPEG preview、ROI 稳定化。没有明显冗余计算。
- 前端 shell 单文件 836KB，解析成本可忽略。但里面有两代代码叠加：旧的纯前端模拟训练（`setInterval` 假进度）+ 虚拟文件系统/演示数据 + 新版后端驱动实现。删掉旧代码主要是可维护性收益（避免状态 bug），速度收益很小。
- mixly block coding：common 55MB（blockly 资源）、node_modules 生产依赖只有 5.2MB，体积正常。`boards/default` + `boards/default_src` 共 354MB 只在开发仓库，不进 DMG，不用管。

可做的速度项：
1. 包变小本身带来冷启动收益（onedir 模式要解压校验的文件少了）。
2. 退役 Streamlit 后 PyInstaller 构建时间和 import 图都变小。
3. 删除 shell 旧模拟代码，消除两套训练状态机互相干扰的隐患（阶段 2 已经证明这条链脆弱）。
4. 真要再压启动速度，下一步先测量：窗口出现时间、首次预览帧时间、首次训练时间，再决定优化点，不建议凭感觉动。

## 三、建议执行顺序

1. 安全清理：sidecar 排除 `*.bak_*`、docs/tests/ide-debug/Windows exe；spec 排除 `tensorflow/include`、`PyObjCTest`。打包后跑一遍训练+预览 smoke。
2. 验证 clang 运行时是否必需，不需要就排除。
3. 决定 Streamlit 退役时间：等儿童模式 UI 验收后，把 `--legacy-ui` 降级为开发专用，发布包不再打 Streamlit。
4. 删除 shell 旧模拟训练代码（单独提交，便于回滚）。
5. 每次打包后记录 DMG 体积，量化收益。

## 四、第一轮实施结果（2026-12-29）

分支布局：AItraining `perf/packaging-cleanup`（基于 `a09f3d3`）、aioscout-desktop `perf/packaging-cleanup`（基于 `main`），superproject 不动分支，只更新文档和指针。

已提交：
- AItraining `e9b3bda` `perf(packaging): exclude tensorflow headers from bundle`
- aioscout-desktop `7cc4084` `perf(packaging): prune stray backups and platform junk from sidecars`

实测收益：
- training sidecar：1.6GB → 1.3GB（`tensorflow/include` 270MB 已排除）
- mixly sidecar：583MB → 298MB（备份库、docs/tests、ide-debug、Windows exe 已排除）
- 合计省约 555MB，打包后真实训练 smoke（建项目 → 导入 48 张样本 → 训练 → 完成）通过，退出干净。

修正调查时的误判：`clang` 和 `PyObjCTest` 只在开发 venv 里，本来就不进 PyInstaller 产物，不用处理。`templates/`（35MB）是 workshop 示例项目，是有意打包的，保留。`TFLiteTrainingConsole` 暂时保留，方便排查打包问题。

待办：Streamlit 退役（约 250–300MB）、shell 旧模拟训练代码删除、DMG 整包体积复测。
