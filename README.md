# Robot Forge

[![CI](https://github.com/flowinginthewind700/robot-forge/actions/workflows/ci.yml/badge.svg)](https://github.com/flowinginthewind700/robot-forge/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

**在线演示 / Live demo: <https://flowinginthewind700.github.io/robot-forge/>**

一个可以本地构建、完全离线运行的机器人动作工作室（rebuild of the *Build Your Own Robot* studio，
原站点 <https://canonmimic.github.io/build-your-own-robot/>）。选一台机器人、用滑杆改造它的身体，
然后让它跳舞、走路、跳跃、做手势——动作既可以是预录制的回放，也可以是浏览器里实时跑
MuJoCo + ONNX 策略的物理仿真，最后还能把当前身体上的动作导出为 JSON / CSV 数据。

所有动作数据、物理引擎和模型权重都在本仓库内，运行时不发起任何外部请求。

## 功能

- **15 台机器人**：`g1` `elf3` `h2x` `oli` `luna` `h1_2` `rp1` `a3` `pm01` `e1` `h2` `t1_29v2` `z1` `x2v2` `n1`。
- **身体改造**：30 个滑杆，按 7 个部位分组（Legs / Hips and torso / Arms / Feet / Mass / Strength / Motor tuning），
  改比例、质量、力量与电机参数，蒙皮网格实时随身体变形。
- **60 个动作、8 个分类**：Dance (19)、Act it out (5)、Walk and run (7)、Warm-up (8)、
  Gestures (8)、Jump (6)、Floor (4)、Ball (3)。Floor 和 Ball 在原站点是隐藏分类，这里完整保留。
- **两种播放模式**：
  - *Recorded*：预录制回放，每台机器人 12 条、共 180 条 rollout（40k 更新检查点的仿真结果）。
  - *Live*：浏览器内实时仿真——MuJoCo 4.1.0（WebAssembly）+ ONNX Runtime Web 1.31.1
    加载策略网络，50 Hz 控制。60 个动作 × 15 台机器人 = 900 条参考轨迹全部本地可用；
    改过身体后策略通过重定向（retarget）继续驱动新身体。
- **动作导出**：把当前身体上的单个动作或该机器人全部动作导出为 JSON / CSV。
  每帧包含时间、根位置和全部关节角；元数据记录机器人、动作、fps、来源和身体滑杆值。
- **引导游览（tour）**：首次进入的分步引导；响应式布局适配桌面 / 平板 / 手机。
- **中英双语界面**：浏览器语言为中文时默认显示中文，其他语言显示英文；顶栏按钮可随时切换，
  选择会被记住（localStorage），也可以用 `?lang=zh` / `?lang=en` 强制指定。
  导出的 JSON / CSV 数据保持英文字段，便于程序处理。

## 快速开始

要求 Node.js >= 18（仅构建和测试用；页面本身零依赖、无打包器）。

```sh
npm run dev            # 开发服务：src/ + public/ 合并伺服，默认 http://localhost:8080/
PORT=9000 npm run dev  # 自定义端口

npm run build          # 组装 dist/（src + public 原样拷贝，无编译步骤）
npm run preview        # 伺服构建产物 dist/
```

`dist/` 是纯静态目录，也可以放到任意静态服务器（nginx、GitHub Pages 等）上直接使用。

## 测试

```sh
npm test               # 身体数学：滑杆 -> 模型变换，与 MuJoCo 和存储张量对账
npm run test:engine    # 端到端 live 引擎：真实 MuJoCo WASM + 真实 ONNX 图，
                       # 覆盖原始身体 / 改造身体 / 机器人间动作迁移（carry）
npm run test:all       # 以上全部
```

两个测试都在 Node 里直接加载 `public/data/` 的运行时与数据，不需要浏览器。

## CI/CD

`.github/workflows/ci.yml`：推送到 `main` 或提 PR 时自动运行构建和全部测试；
`main` 上测试通过后自动把 `dist/` 发布到 GitHub Pages（上面的在线演示地址）。

## 目录结构

```text
src/
  index.html          页面骨架
  styles.css          全部样式（含响应式）
  main.js             应用装配：状态、UI、播放/仿真调度、导出入口
  modules/
    engine.js         LiveEngine：MuJoCo + ONNX 实时仿真、参考跟踪、动作切换
    kinematics.js     正运动学、四元数/矩阵工具、目标点计算
    retarget.js       参考动作到（改造后）身体的重定向
    bodymodel.js      30 滑杆 -> 身体参数（比例、质量、电机）的数学
    skinwarp.js       蒙皮网格随身体变形
    scene.js          Three.js 场景、相机、舞台
    export.js         JSON / CSV 动作导出
    tour.js           分步引导
  vendor/             three.module.min.js (r128)
public/
  data/               全部数据与运行时（见下）
  fonts/              IBM Plex Sans / Mono（含 OFL 许可）
scripts/
  build.mjs           src + public -> dist
  serve.mjs           静态开发服务器（no-store，--dist 切换产物）
  test-body.mjs       身体数学测试
  test-engine.mjs     live 引擎端到端测试
```

## 数据资产（public/data/，约 236 MB）

| 文件 | 内容 |
| --- | --- |
| `config.json` | 站点配置：15 基座、30 滑杆定义、60 动作清单、rollout 元数据 |
| `base_<robot>.json` × 15 | 每台机器人的 MuJoCo 模型（bodies / geoms / meshes / 站立姿态） |
| `roll_<robot>.json` × 15 | 每台 12 条预录制 rollout（共 180 条） |
| `live_<robot>.json` × 15 | 每台 60 个动作的 live 参考轨迹 + 策略输入输出规格 |
| `live_index.json` | live 数据索引：bodies / motions / 文件清单 / sha256 / 控制频率 |
| `mujoco.js` + `mujoco.wasm` | MuJoCo 4.1.0 WebAssembly 运行时 |
| `ort.wasm.min.js` + `ort-wasm-glue.js` + `ort-wasm.wasm` | ONNX Runtime Web 1.31.1 |
| `policy_onnx_part{0,1,2}.json` | 策略网络 ONNX 权重（base64 分片，运行时拼接） |

数据与原站点逐字节一致（sha256 校验记录在 `live_index.json`）。字体见 `public/fonts/`。

## 代码规范

- 原生 ES modules，无框架、无打包器；`src/` 下手写代码统一 2 空格缩进、LF、UTF-8（见 `.editorconfig`）。
- `public/data/` 与 `src/vendor/` 是第三方运行时和数据资产，**不要重排格式或改动内容**。
- `dist/` 为构建产物，不入库（见 `.gitignore`）。
- 改动 `src/modules/bodymodel.js` / `engine.js` / `retarget.js` 后请跑 `npm run test:all`。

## 来源说明

本项目是对公开站点 *Build Your Own Robot*（canonmimic）的离线重建，用于本地学习与研究。
机器人模型、动作数据与策略权重的版权归原作者所有；页面内保留了原站点的署名链接。

## 许可

- 应用源码（`src/` 手写代码与 `scripts/`）：[MIT](LICENSE)。
- 第三方运行时、字体、机器人模型、动作数据与策略权重保留各自许可与版权，
  详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
