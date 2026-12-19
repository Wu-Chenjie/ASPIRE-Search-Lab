# ASPIRE F450 装配模型

这是按两张实装参考照片、公开规格和 Livox 原厂几何建立的毫米制审查模型。与 ROS 仿真独立，不能把这里的名义外参直接用于定位或飞控。项目只跟踪参数化源文件和装配说明，生成的实体、网格和渲染留在仓库外。

- `airframe.py` 生成 STEP 和供 Blender 使用的三角网格。参数在文件顶部，局部几何见各部件函数。坐标原点是下中心板底面中心，X 前、Y 左、Z 上。
- `studio.py` 输出 Blender 装配、GLB 和七个视图。GLB 采用米和 Y 向上。每个一级装配分组都有独立的父对象。印字和渲染倒角仅出现在可视化版本中。
- `guide.html` 是可编辑的中文尺寸、接线和重量说明，和渲染图放在同一目录。浏览器按 A4 原比例打印，启用背景并关闭浏览器页眉页脚。
- `viewer.html`、`review.js` 和 `bundle.mjs` 将 GLB 嵌入可离线打开的 `F450.html`，支持旋转、分层、部件单独显示和接线检查。

## 复现

使用 Python 3.13 和 Node.js，在仓库外的新目录中操作。先从 [Livox 官方下载页](https://www.livoxtech.com/mid-360/downloads) 获取 2023-01-10 的 **Mid-360 3D Model**，保存为 `mid-360-asm.stp`。原厂几何权利归 Livox，公开仓库未收录原文件。三维查看页内嵌 three.js 的 MIT 许可。

从仓库根目录执行以下命令，先把 `job` 改为本次新目录并将上述文件放入其中。

```sh
src="$PWD/hardware/f450"
job="$HOME/F450-review-01"
cd "$job"
python3 -m venv cad
cad/bin/python -m pip install build123d==0.15.0
cad/bin/python "$src/airframe.py" mid-360-asm.stp data
python3 -m venv studio
studio/bin/python -m pip install bpy==5.2.6
studio/bin/python "$src/studio.py" data release publish render
cp data/ASPIRE-F450.step "$src/guide.html" release/
cp "$src/review.js" "$src/viewer.html" "$src/bundle.mjs" .
npm install --no-save three@0.180.0 esbuild@0.28.2
node bundle.mjs release
```

## 边界

装配基于 450 mm 对角轴距和 240 mm 桨径。按原版 Pixhawk 1、Jetson Nano B01、4S 4000 mAh、匿名 V4 和 TFmini-S 占位。机臂截面、安装件、桨翼型、线束、减振件和连接器为近似设计。模型保留厂商 STEP 中的壳面，部分插接端、螺钉和卡夹用相接或重叠实体表示，不可直接用于加工、制桨或计算质量惯量。

预估总重约 2.13 kg，高于 [DJI 原版 F450](https://www-v1.dji.com/es/flame-wheel-arf/spec.html) 的 0.8–1.6 kg 推荐起飞范围。2212 的 KV、4S 与 9450 组合额定值、ESC 和实机载荷仍需确认。详见装配说明中的资料链接和复核项。
