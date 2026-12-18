# HKSOP Planner

从样品原点的光场要求出发，选择可安装的板面，给出每个物理端口及其到样品的末端映射。到这里 Planner 的任务结束。Layer 接收板内的标准端口，再安排光源到这些端口的光路。

**版本 0.2.0 · HKSOP/0.7 · Python 3.11+**

```text
实验需求 → sample.intent.json → 选择方向、安装面和末端转接
                                      │
               样品 ← P1.terminal.json ← P1.intent.json ← Layer
                                      │
                            layer.json 汇总所有端口
```

## 上手

安装需要 Git。依赖锁定到 [HKSOP Optics 1.2.0](https://github.com/ustcredapple-dotcom/HKSOP-Optics-MCP/tree/e151eb1f5c6aa23c85f0535c1a41d1a9e817c009)。源码仓库支持直接用已安装该依赖的 Python 运行 `python -m hksop_planner`。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install '.[mcp]'
hksop-planner sample examples/oblique.json > sample.json
hksop-planner plan examples/oblique.json --out out/oblique
hksop-planner plan examples/auto-mot.json --out out/mot
hksop-planner plan sample.json --frame out/oblique/frame.json --out out/replay
```

仅用 CLI 可安装 `python -m pip install .`。不带 `--out` 时结果写到标准输出。使用新目录或空目录，避免沿用旧解。状态码 0 表示有几何候选，2 表示本轮没有找到候选，1 表示输入或执行错误。命令行参数解析错误也可能返回 2，以 JSON 的 status 为准。

AI 可以使用[仓库技能](.agents/skills/hksop-planner/SKILL.md)。将 `hksop-planner mcp` 作为 stdio 命令交给宿主。三个工具分别是 `sample_intent(request)`、`plan_frame(request)` 和 `read_plan(result_id, pointer, offset)`。前两个接收下述请求对象，第三个按 JSON Pointer 读取完整结果，例如 `/layer/ports/0/intent`。拼接 text 到 next_offset 为空。结果只保留在当前进程最近 8 次调用的内存中。自然语言提取由宿主 AI 完成。

## 从实验描述到样品

三种输入选一种。统一使用 mm、nm、度、mW 和 MHz。

- `mot` 用于三轴 MOT。指定 channels 与 tolerance_deg 后，默认 X、Y、Z 三条入射轴，各带一次理想回返。90° 约束施加在三条独立轴之间。同轴正反两次通过天然反向。自定义 axes 时，给每轴 id 和 direction。可选 about 指定旋转轴，offsets_deg 指定允许偏角。省略偏角列表则尝试 0、正负半容差和正负全容差。未给 about 的自定义轴保持固定。无回返可设 retro 为 false。
- `requirements` 描述一般任务，见[双色斜入射](examples/oblique.json)。每条 axes 条目定义一个独立物理输入。direction 是入射到样品的传播方向，alternatives 是允许替换的方向列表，retro 默认关闭。每条轴的 channels 定义同轴通道，每通道给 wavelength_nm 和 radius_mm。可给 power_mw、freq_shift_mhz 和三分量 stokes_mw，回返可给 return_power_mw、return_stokes_mw。样品验收目标和板内输入功率分开保存。可选 angles 各项为 a、b 两条轴的 ID 以及 target_deg、tolerance_deg。
- `sample` 或直接输入原生文档，读取本工具生成的 HKSOP/0.7 样品意图。为了防止忽略手改的约束，会核对整个图和需求记录。任意其他 HKSOP 图尚不能自动反解。

原生图把方向选择编译成 design 因素和互斥 domain，单位向量点积定义 target，余弦上下界定义 accept。HKSOP 原生 trace 逐个复算候选。机械方向使用离散设计选择。原库 tune 需要标定后的 RF 器件映射，本工具不会伪造射频标定或宣称连续调节范围。

## 框架工程标准

| 约束 | Planner 的处理 |
| --- | --- |
| M6 螺纹孔，两个方向孔距均为 25 mm | 以每个可用面的左下角为基准，孔 (i,j) 的中心为 (12.5 + 25i, 12.5 + 25j) mm，从 (0,0) 开始。 |
| 最外排孔中心距四边各 12.5 mm | 新板宽深必须为 25 mm 的整数倍，不修改指定库存尺寸。默认 200 × 150 mm，每面为 8 × 6 个孔位。 |
| 框架支撑杆外径至少 38 mm | 以[麓邦 Ø38 mm 无基座光学接杆](https://www.lbtek.com/product/386)为规格参照。小于 38 mm 的支撑输入直接拒绝，更粗的杆按实际直径检查。 |

转接件底座从占地内选择 M6 孔，保留光学交点。底座中心、螺孔中心、光束中心可以不同。背面 j 轴反向，在螺孔深度尚未确认时，正反面同一孔柱只能占用一次。12.5 mm 用于孔中心边距。Ø38 mm 杆半径为 19 mm，因此靠边第一排不能容纳全杆截面，最靠边的可用行距边 37.5 mm。

合成框架默认每板在同一可用面四角附近预留四根杆。设置 `settings.support_diameter_mm` 和 `support_length_mm` 可更改杆径和占位长度，默认 38 和 50 mm。杆长与四角方案是规划假设。支持的 Ø38 mm 目录长度会附参考型号，其余尺寸只做几何预留。支撑杆用外接长方体检查板体、光束、镜架、障碍和其他杆件，安装面另一端的承力连接、螺纹深度、抗倾覆和刚度仍需核查。小镜架的 `foot_mm` 描述它自己的底座，独立于框架立柱直径。

已有板可以逐块提供 `"grid":{"thread":"M6","pitch_mm":25,"edge_mm":12.5}`。缺少声明时只保留原几何，`layer.grid_unconfirmed` 列出待核对板，转接件的 hole_ij 为空。未给支撑的已有板列入 `layer.supports_unconfirmed`。旧板的非标准孔阵可保留为未确认的几何，禁止改写实际尺寸后冒充标准板。对无法确认的现有支架，另将实际占用包络加入 obstacles。

## 框架输入

`frame` 可以直接放在请求里，或由 `--frame` 传入单独的 JSON 对象。原点默认是样品，可用 sample_origin_mm 指定样品在框架里的位置，坐标轴平行。程序将板和障碍的坐标一起换算到样品系。下表所有尺寸均用 mm。

| 字段 | 约定 |
| --- | --- |
| boards | 已有板列表。每板给 id、实体中点 center_mm、厚度方向 normal、板内轴 u、size_mm 为宽深厚、sides 为 front、back 中允许的一面或两面。normal 与 u 必须是正交的带符号笛卡尔轴。|
| stock | 无已有板时的备选板型列表。每种给 size_mm、sides 和可选 normals。省略时使用 200 × 150 × 12 单面板，尝试六个法向。矩形库存板还可绕法向旋转 90°，保留原可用面。已有板与备选板互斥。|
| supports | 固定板支撑列表。每项给 board_id、side、孔序号 ij、diameter_mm、length_mm。需先声明对应板的 grid。支撑杆沿安装面的外法向。|
| default_mount | 默认 heights_mm 为 [50]，max_overhang_mm 为 0，roles 为 feed 和 retro。伸出能力只用于入射折转。|
| mounts | 按板 ID 指定安装能力，整条覆盖 default_mount，省略字段取程序默认值。|
| obstacles | 障碍数组。box 给 id、kind、min_mm、max_mm。coil 给 id、kind、center_mm、axis、inner_radius_mm、outer_radius_mm、thickness_mm。环形绕组保留中心孔，线缆或支架可分别给包围盒。|

面原点在对应的表面中心，v = n × u，背面同时翻转 n 和 v。标准端口只能沿局部 ±u、±v。每个模块拥有独立参考面，二维 layout 接口另换算为从该面左下角量起。板上安装包围盒、光束半径、镜面斜投影、其他板和障碍共同参与回溯。允许光束相交，禁止第三方实体侵入光束。合成时优先复用已有候选板，再尝试新板。沿入射反向和回返正向分配资源。

可选 `settings` 默认值见 [Settings](hksop_planner/scene.py)。distances_mm 为新板和共面光路的采样距离 [160,240,320,400]，min_distance_mm 为 40，setback_mm 为 45，foot_mm 为 32 的方形安装包络，clear_radius_mm 为 12.7，clearance_mm 为光束加放的 1。最多 65,536 组联合方向，budget 默认 50,000 次搜索访问。按总夹角绝对误差升序返回首个几何可行解。有限采样和保守包络会漏掉可行布局，unknown 不能证明物理无解。

## Layer 接口和范围

| 文件 | 内容 |
| --- | --- |
| sample.intent.json、sample.selected.json | 原始样品意图和本次选定的方向因子。后者可用 HKSOP trace 复算，区分未达理想目标与超出验收范围。 |
| frame.json | 已转成样品坐标、可作固定框架重用的板、孔阵、支撑和障碍。重放时另保留原 settings。 |
| P1.intent.json 等 | 每个标准端口的原生 HKSOP 输出要求。一个物理端口可以含多个波长矢量。 |
| P1.terminal.json 等 | 板面变换、传播、反射、样品通过和可选回返的 HKSOP 映射图。 |
| layer.json | 本仓库约定的 Layer-1 交接包。每个端口含原生意图、终端映射、二维 receiver、指向端口的 endpoint 和对应样品目标。另含各板、面、障碍、安装包络和已占光段。 |
| plan.json | 选择依据、几何解、检查结果、待确认项和排除原因。找不到解时只导出此文件和原始样品意图。 |

Layer 应按板和安装面分组，在同一面联合使用 receiver，连接到其 entry，沿光传播方向读取角度。上游规划需保留 reserved 内的光段和实体、supports 中的立柱包络以及已用螺孔，通过本端口时允许相接。每个转接件的 hole_ij 使用面局部编号，hole_mm 为样品系位置。Layer-1 是本项目的交接约定，现有 HKSOP layout 直接接受的是其中的 receiver 节点和板尺寸。

[斜入射例](examples/oblique.json) 借用主平台的方向、下板和高度关系。样品原点为示意基准，顶板只取 250 × 250 mm 示意区域，标准孔阵、伸出能力和镜架包络是示例假设。求解目标是穿过样品，不能用它判断在用装置是否对准。[三轴例](examples/auto-mot.json) 使用合成线圈和示例角容差。两例均不含私有 CAD。

模型使用标称几何、理想平面镜和恒定光束半径。终端图在工作点检查位置至 1e-6 mm 和单位方向分量至 1e-9，这些是数值一致性阈值。实际孔位、支架刚度、玻璃折射、有效口径、损耗、偏振、功率和实验性能待后续确认。程序没有连接实时设备，也不会合成上游光路或批准制造。

## 开发验收

执行测试前请阅读 [AGENTS.md](AGENTS.md)。回归集涵盖 HKSOP 原生图、角度容差、安装资源、遮挡、层间转接和实际二维接收节点。AI 首次使用另做独立盲测。
