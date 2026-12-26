# DogPad 静态站姿图

[中文](#使用) | [English](#english)

## 使用

手机用 `stand.png` 显示静态站姿，电机通信异常时叠加 `alerts.png` 中对应的红色刚体。两张图都用 [原始 URDF](../../../custom_dog_description/urdf/custom_dog.urdf) 和描述包中 17 个原始 STL，在 0.32 m 名义站姿下离线渲染。站姿图保留原模型材质。告警层沿用原相机、几何与光照，仅改变指定关节子刚体的颜色，并通过全模型深度测试保留遮挡关系。红色标识通信异常涉及的关节，画面不代表实时关节姿态。`robot.js` 和 WebGL 查看器只用于开发机上的生成和校验。

`alerts.png` 每格 570 × 390 像素，按行排列为 4 列、3 行。编号与 `sdk_joint_order` 一致，依次为 FR、FL、RR、RL，每腿髋、大腿、小腿。编号从 0 开始。第 i 格的列号为 `i % 4`，行号为 `Math.floor(i / 4)`。例如第 6 格只覆盖右后髋。固定关节的足端和躯干均不参与着色。

## 重新生成与测试

更改 URDF、STL 或查看器后，在此目录用 Node.js 22 或 24、npm 和支持 WebGL 的本地 Chromium 重建。构建依赖只装在开发机。机器人和手机运行时不依赖 npm 或外部 CDN。

```bash
npm ci
npm run build
node snapshot.mjs /path/to/chromium --write
node test_pad.mjs /path/to/chromium
```

`build.mjs` 从描述包的 `config/model_manifest.json` 读取关节顺序和规范模型路径，用两组非对称关节角核对全部 link 的正运动学。修改名义站姿时同步核对 [controllers.yaml](../../config/controllers.yaml) 和 `viewer.js` 的 `stand`。

`snapshot.mjs` 使用本地回环 HTTP 服务读取原始网格，逐件校验 WebGL 首帧上传的顶点和法向字节、面数以及材质 RGBA，并检查 12 格告警图的可见像素、颜色及总覆盖范围。脚本同时测试姿态更新、空闲不重绘、暂停、复位、释放、缺失文件和 WebGL 回退。`--write` 同时生成两张 PNG，省略该选项只做测试。不同浏览器或 GPU 的抗锯齿可能导致 PNG 字节不同。`test_pad.mjs` 使用模拟 GATT 检查整页操作。这些测试不覆盖真实 iPhone 性能和无线传输。

## 来源与许可

- 使用 [urdf-loader](https://github.com/gkjohnson/urdf-loaders)（Apache-2.0）和 [Three.js](https://github.com/mrdoob/three.js)（MIT）解析本地 URDF。浏览器端复用 Three.js 数学模块。构建和测试版本固定在 `package-lock.json`。
- 上游 [Woh43/custom_dog_stack](https://github.com/Woh43/custom_dog_stack/tree/6c776de8deb76b8fd565cd80f16ac6a4cc8b635d) 的根许可证为 MIT，原描述包声明为 Proprietary。保留两项原声明，不改变模型许可。`robot.js` 文件头保留 Three.js 和模型的版权与许可证信息。

## English

The pad uses a fixed `stand.png` rendered at the nominal 0.32 m stance from all 17 original STL meshes with the URDF transforms and colors. A motor communication alert overlays the visible portion of the affected joint's child link in red. The 4-column, 3-row `alerts.png` sprite contains 570 × 390 pixel tiles in SDK joint order. The offline renderer uses identical geometry, lighting, camera and depth tests for both images. Rebuild both after a model or viewer change with the commands above. Omit `--write` to test without replacing either image.

Pinned build tools include urdf-loader (Apache-2.0) and Three.js (MIT). The bundle includes Three.js math and the original notices. The upstream model repository lists MIT while its package declares Proprietary. Both notices are preserved without relicensing the model.
