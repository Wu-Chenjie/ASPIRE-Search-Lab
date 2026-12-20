# ASPIRE F450 装配模型

这是按套件、底面、传感器与脚架照片、公开规格和 Livox 原厂几何建立的毫米制审查模型。与 ROS 仿真独立，不能把这里的名义外参直接用于定位或飞控。项目只跟踪参数化源文件和装配说明，生成的实体、网格和渲染留在仓库外。

- `airframe.py` 生成 STEP 和供 Blender 使用的三角网格。参数在文件顶部，局部几何见各部件函数。坐标原点是下中心板底面中心，X 前、Y 左、Z 上。
- `studio.py` 输出 Blender 装配、GLB 和十三个视图。GLB 采用米和 Y 向上。每个一级装配分组都有独立的父对象。印字和渲染倒角仅出现在可视化版本中。
- `guide.html` 是可编辑的中文尺寸、接线和重量说明，和渲染图放在同一目录。浏览器按 A4 原比例打印，启用背景并关闭浏览器页眉页脚。
- `viewer.html`、`review.js` 和 `bundle.mjs` 将 GLB 嵌入可离线打开的 `F450.html`，支持双板对照、底面视图、脚架试装、螺丝分解和原有的整机与接线检查。

## R02 安装设计

- [F450 兼容板图纸](https://www.electronicscomp.com/image/catalog/F450-PCB.pdf) 给出了上板 106 × 106 和下分电板 180 × 118 的名义尺寸。上板每臂四孔，跨距 16 × 23。下板每臂两孔，跨距 22。孔组相对中心位置、长槽和窗口由照片拟合。
- [F450 手册](https://dl.djicdn.com/downloads/flamewheel/cn/F450_User_Manual_v2.2_cn.pdf) 原配机架螺丝为 24 颗 M2.5 × 6。图中下板保留 8 颗，上板穿过 2 mm 转接板改为 16 颗 M2.5 × 8。对照 [机臂图纸](https://www.electronicscomp.com/image/catalog/F450-F550-Arm.pdf) 和实物嵌件，实测后选长。
- 脚架外包按 330 × 265 × 190。两道弓架中心暂设为 X = ±77，长槽中心 Y = ±18。四颗 M3 × 18 由上向下穿槽，配 G10 压条、托板、上下平垫和防松螺母。需实测安装面与孔槽、检查绝缘和承力。详见说明第 7–10 页。
- `F450-mounts.step` 只含两块原板、脚架、托板、压条及脚架紧固件。上板保留整机安装高度，隐藏了支撑它的机臂。完整结构见 `ASPIRE-F450.step`。单看安装件时可依次隐藏 20、21 组。
- DXF 按装配 XY 坐标导出。Upper / PDB 是上板和下板，Spreader 是四柱载荷转接板，Cradle 是电池托板。Key 为后右定位压条，前部用其绕 Z 旋转 180° 的副本。Bridge 为下压条。侧别按机头朝前、左侧为正 Y。PROFILE 表示平面轮廓，另设上面凹槽、底面凸台和下侧沉孔图层。凹槽与凸台切勿按通孔处理。
- 双板图和纸样直接取自对应 STEP 实体的平面。按 A4 原比例打印第 10 页，先量 50 mm 标线。修改模型参数后请同步核对说明、查看器文案和红色孔位标注。

## 复现

使用 Python 3.13 和 Node.js，在仓库外的新目录中操作。先从 [Livox 官方下载页](https://www.livoxtech.com/mid-360/downloads) 获取 2023-01-10 的 **Mid-360 3D Model**，保存为 `mid-360-asm.stp`。原厂几何权利归 Livox，公开仓库未收录原文件。三维查看页内嵌 three.js 的 MIT 许可。

从仓库根目录执行以下命令，先把 `job` 改为本次新目录并将上述文件放入其中。

```sh
src="$PWD/hardware/f450"
job="$HOME/F450-review-02"
cd "$job"
python3 -m venv cad
cad/bin/python -m pip install build123d==0.15.0
cad/bin/python "$src/airframe.py" mid-360-asm.stp data
python3 -m venv studio
studio/bin/python -m pip install bpy==5.2.6
studio/bin/python "$src/studio.py" data release publish render
cp data/*.step data/*.svg "$src/guide.html" release/
mkdir -p release/DXF
cp data/*.dxf release/DXF/
cp "$src/review.js" "$src/viewer.html" "$src/bundle.mjs" .
npm install --no-save three@0.180.0 esbuild@0.28.2
node bundle.mjs release
```

## 边界

装配基于 450 mm 对角轴距和 240 mm 桨径。按原版 Pixhawk 1、Jetson Nano B01、4S 4000 mAh、匿名 V4 和 TFmini-S 占位。机臂截面、安装件、桨翼型、线束、减振件和连接器为近似设计。模型保留厂商 STEP 中的壳面，部分插接端、螺钉和卡夹用相接或重叠实体表示，不可直接用于加工、制桨或计算质量惯量。

预估总重约 2.25 kg，高于 [DJI 原版 F450](https://www-v1.dji.com/es/flame-wheel-arf/spec.html) 的 0.8–1.6 kg 推荐起飞范围。2212 的 KV、4S 与 9450 组合额定值、ESC 和实机载荷仍需确认。详见装配说明中的资料链接和复核项。
