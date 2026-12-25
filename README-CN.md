# BlackEngine-Physics3D

面向游戏手感的**教学级 3D 刚体物理库**，给 [BlackEngine](https://github.com/neko233-com) 用，全
[Wang](https://github.com/neko233-com/wang) 实现。球体 + 有向长方体 + 无限平面，真四元数旋转，
顺序冲量求解器 + 库仑摩擦，休眠，射线检测，爆炸锥形冲量，以及弹道预测/瞄准求解等玩法辅助。

追求的是**手感**不是科研精度：愤怒的小鸟级弹弓、会被撞翻的木箱、会弹会停的球、静置后自动休眠，
500 个刚体的场景 1 ms/步。

- 包名 `blackengine-physics3d` `0.1.0`
- 入口 `src/Lib.wang`，命名空间 `physics3d`
- 测试 `tests/Physics3D.test.wang`：**16/16 全绿**
- 基准 `bench/Bench.wang`（native AOT，数字见下）

## 快速上手

```wang
import "../src/Lib.wang" as p;

fn main() {
    let w: p.World = p.NewWorld();               // 重力 -9.81，60 Hz，8 次迭代
    w.AddPlane(0.0, 0.0, 0.0, 0.0, 1.0, 0.0);    // 地面 y = 0
    let crate: int32 = w.AddBox(0.0, 0.6, 0.0, 0.5, 0.25, 0.5, 1.0);
    let ball: int32 = w.AddSphere(-2.0, 1.5, 0.0, 0.4, 1.0);
    w.SetRestitution(ball, 0.85);
    w.SetVelocity(ball, 7.0, 2.5, 0.0);

    var i: int32 = 0;
    while (i < 600) {
        w.Step(1.0 / 60.0);                      // 累加器，最多 6 个子步
        i += 1;
    }
    Io.Println("crate y=" + ToString(w.PosY(crate)) + " asleep=" + ToString(w.IsSleeping(crate)));
}
```

## 能力清单

| 分区 | API |
| --- | --- |
| 世界 | `NewWorld`、`NewWorldGravity(gy)`、`SetGravity`、`Step(dt)`、`StepFixed()`、`Iterations`、`FixedDt`、`MaxSubSteps` |
| 刚体 | `AddSphere`、`AddBox`、`AddPlane`、`RemoveAt` |
| 读状态 | `PosX/Y/Z`、`VelX/Y/Z`、`QuatX/Y/Z/W`、`AngVelX/Y/Z`、`RadiusOf`、`MassOf`、`TagOf`、`IsSleeping`、`IsStatic`、`SpeedOf`、`KineticEnergy`、`AwakeCount`、`BodyCount` |
| 写状态 | `SetPosition`、`SetVelocity`、`SetAngularVelocity`、`SetEuler`、`SetRestitution`、`SetFriction`、`SetTag`、`ApplyImpulseTo` |
| 查询 | `Raycast(...) -> Hit`、`PointBodies`、`ContactCount`、`ContactAt(i)` |
| 玩法 | `Explode(x,y,z,半径,强度)`、`PredictArc`、`AimSpeedToHit` |
| 调参 | `SLOP`、`CORRECTION`、`MAX_SPEED`、`MAX_ANGVEL`、`SLEEP_*`、`REST_THRESHOLD` |

质量属性按形状推导：球 `I = 0.4·m·r²`；长方体用三主轴惯量的各向同性平均
`m·((a²+b²)+(b²+c²)+(a²+c²))/36`，保持逆惯量为标量，对玩法尺度的木箱表现正确。

## 接引擎（`src/Adapter.wang`）

每帧调用，纯读取、只有一份输出列表：

| 函数 | 输出 |
| --- | --- |
| `PackTransforms(w)` | 每个刚体 8 个 float：`x,y,z,qx,qy,qz,qw,awake`，下标 = 刚体 id |
| `PackVelocities(w)` | 每个刚体 6 个 float：`vx,vy,vz,wx,wy,wz` |
| `PackImpacts(w, minImpact)` | 只回传撞击强度超过阈值的接触：`A,B,nx,ny,nz,depth,impact` |

空间层也在这个表里（渲染与玩法挂在同一个 world 上）：

| `ApplyBroadphase(w, kind, cell)` | -：按玩法配置选 SAP（`0`）或网格（`1`）；`cell <= 0` 按场景范围自动推 |
| `PackAOI(ao, viewer, near, far)` | 单观察者可见集合，`id, lod` 对（`STRIDE_AOI_VIEW = 2`），直接喂渲染 |
| `PackRange(ao, x, y, z, r)` | 半径内 id（`STRIDE_RANGE = 1`），按 id 排序——联机取「前 N 个」每端一致 |

下标即刚体 id 是硬约定：调用侧可以自己维护一份平行的 mesh 数组，不必建 map。

## 求解器设计

步进顺序（教科书序）：`整合速度 → 粗筛 → 求解速度 → 整合位置 → 位置修正 → 休眠更新`。

1. **粗筛** AABB 每步在位置修正后重建，X 轴扫描排序。
2. **精筛** 球/球、球/箱（局部 clamp）、球/平面、箱/平面（最多四个角低于平面）、箱/箱（15 轴 SAT，3+3+9 叉积）。
3. **接触流形** 箱/箱取 B 沿法向**最深的面**，按 0.005 带宽取最多 4 个顶点。改成“B 的顶点是否在 A 内”会在箱体歪几十分之一毫米时丢一半接触点，而两点对角流形允许上箱一边翘一边继续下陷——这正是堆叠自己散架的根因。
4. **速度求解** `Iterations` 次迭代、累积并钳制的法向冲量（总冲量只能推开不能拉近）。恢复系数在循环**之前**冻结成目标速度 `Bias = -e·vn0`，循环把 `vn` 推向 `Bias`。在循环内重算 `(1+e)·vn` 的不动点是 `vn = 0`，等于把所有弹跳体悄悄变成完全非弹性。穿透深于 `SLOP` 时叠加 Baumgarte 项（`BAUMGARTE·(depth−SLOP)/dt`，上限 `MAX_BIAS`），否则重堆叠会在两次位置修正之间持续下沉。
5. **摩擦** 由法向推出**两条确定性切向**（不跟随实时速度），各自累积冲量、一起钳到半径 `μ·JN` 的圆锥内。只有一条切向会让与之正交的方向完全没阻尼；不累积的一遍必须挪到迭代外，而那样会被迭代次数放大——两种错法都表现为“堆叠自己侧滑散架”。
6. **位置** 移动后分离修正：`max(depth − SLOP, 0)·CORRECTION / 逆质量`。
7. **休眠** 用位移判定（`moved < SLEEP_MOVE` 或够慢，且自旋小，持续 `SLEEP_TIME`）。只按速度阈值永远触发不了：求解器抖动让瞬时速度总在阈值之上。沉睡体只被速度超过 `WAKE_SPEED` 的邻居唤醒。

四元数按 `q += 0.5·ω×q·dt` 积分后归一化；世界→局部用单位四元数旋转矩阵的转置，任意朝向下箱角坐标都精确。

## 基准（native AOT，60 Hz，8 次迭代，300 步）

| 场景 | 刚体 | 接触 | ms/步 |
| --- | --- | --- | --- |
| 3 列 × 3 箱 | 10 | 7 | 0.09 |
| 6 列 × 3 箱 | 19 | 17 | 0.13 |
| 216 球落地静置 | 217 | 196 | 0.41 |
| 512 球落地静置 | 513 | 196 | 1.24 |
| 96 箱 + 96 球 | 193 | 494 | 1.94 |

高度要用迭代数换：6 层积木塔在 `Iterations = 30` 下稳定（塔本身 0.5 ms/步），默认 8 次够 3 层堆。
按每层约 5 次迭代预留，非塔类场景保持默认。

复现：`wang build-bin -o /tmp/bp bench/Bench.wang && /tmp/bp/blackengine-physics3d`。

## 已知边界（0.2.0）

- 堆叠：`Iterations = 30` 下**6 层稳定**；8 层仍会倒，因为 Gauss–Seidel 的收敛速度随层数线性变差，固定迭代预算不够用。代码里有接触冲量缓存（`Warm`、`WarmCache`，按“刚体对 + A 局部坐标系 2 mm 量化的接触点”做 key，并加 3 mm 点校验），但**默认关闭且不建议开**：5–8 层实测在 8 次迭代下中性偏差、30 次迭代下更差——缓存冲量落到流形另一个角点等于纯力矩。它只是将来上块求解器的脚手架。
- 形状只有球、箱、无限平面；没有胶囊、网格、三角面。
- 静态对静态直接跳过；没有 CCD，请把速度控制在 `MAX_SPEED`（120 m/s）以内。
- 沉睡体只被接触唤醒，射线命中不会唤醒。

### 叠放实测（0.4.1，`bench/Stacking.wang`）

AOT，Windows amd64（macOS arm64 只差几毫米）。900 步，箱子一个压一个：

| 层数 | 8 迭代 | 16 | 32 | 64 | 128 |
| --- | --- | --- | --- | --- | --- |
| 2 | 稳 | 稳 | 稳 | 稳 | 稳 |
| 4 | 稳 | 稳 | 稳 | 稳 | 稳 |
| 6 | 倒 | 倒 | 稳 | 稳 | 稳 |
| 12 | 倒 | 倒 | 倒 | 倒 | 倒 |

`Warm = true` 的同一张表：2、4 层在 8 迭代能立住，4 层到 32 迭代反而倒，4 层以上任何迭代数都倒——缓存的冲量经常落到流形的另一个角上，净效果是扭矩。两个修法都还没做：持久流形（跨帧保留接触点 id，而不是每帧重新求）和 shock propagation（自下而上求解，把下方刚体当无限质量冻结）。在此之前，搭积木要么用更少更大的块，要么把整座塔预碎成一个刚体。

## Wang 语言坑

- 没有 `int32 → float64` 隐式转换，写 `steps as float64`。
- `Time.NowUs()` 在 macOS AOT 后端不可用，用 `Time.NowMs()`。
- 通过借用的 `Contact` 改刚体会触发 `E_BORROW_WRITE`，冲量走 `Body.ContactImpulse(...)`。
- 字符串不支持 `\"` 转义。

## 测试与构建

```bash
wang test                 # 16 个用例
wang check src/Lib.wang
wang build-bin -o /tmp/bp bench/Bench.wang
```

## 网络同步 / 确定性

`src/Net.wang` 提供锁步（lockstep）与回滚（rollback）所需的一切，不替你决定传输层：

- `Snapshot(w)` / `Restore(w, snap)`：扁平 `float64` 列表，每个刚体 15 个值（`STRIDE_BODY`），头部 3 个值（版本、步号、刚体数）。`Restore` 遇到刚体数不一致直接拒绝，不会写一半。
- `StateHash(w)`：把状态量化到 1e-4 网格后做 FNV-1a。末位差不是玩家能看见的 desync，所以哈希忽略它；真正的分叉会在发生的那一步立刻表现为哈希不同。
- `CmdQueue` / `Cmd`：按步记录玩家输入（`PushImpulse`、`PushHit`）。`ApplyAt(w, step)` 只消费到 `step`，已经模拟过的步会被跳过，迟到的包不会重放。
- `Resim(w, snap, cmds, from, to)`：从快照回滚重演。

求解器本身满足的契约，也是上面这些能成立的前提：固定 `dt`、刚体 id 按创建顺序分配且不复用、步进里没有 wall clock 也没有 RNG、接触点按稳定顺序求解。

边界要说清：同二进制同平台可复现，未证明 arm64 / x86_64 / wasm 之间逐位一致（四元数积分用了 `Math.Sin/Cos`，libm 末位不保证）。哈希的用途正是让你能发现跨平台分叉，而不是悄悄跑两个不同的游戏。

MIT 协议。

## 空间索引 / AOI / broadphase 选择（0.4.0）

`src/Spatial.wang` + `src/AOI.wang` 就是为万人同屏准备的：带 13 个半空间邻域的均匀 3D 网格、负责范围查询的八叉树、以及增量 enter/leave 的 AOI 服务。

- `Grid3D`：每步重建，CSR 布局。每个刚体只登记在**质心那一格**；`Build` 会把格边长放大到不小于最大非巨型体 extent，并用 int64 运算把总格数夹到 `GRID_MAX_CELLS`（1,048,576）。不这么做的话，20 万宽的地面会把 `cols*rows*layers` 溢出成负数，保护判断被跳过，随后直接用这个负数索引——这是实际发生过的崩溃，现在已加固。`Pairs()` 扫 13 个半空间邻域（dz 0..1、dy -1..1、dx 按规则），一对不会被产出两次，无需去重。大于 `8 x cell` 的巨型体（地板、墙）进 `Big` 显式配对。
- `Octree3D`：8 个子节点，`QueryBox` / `QuerySphere` / `Nearest(x, y, z, k)`。重分配只在**未分裂节点首次溢出**时执行；每次插入都重跑是 O(n²)（实测 8k 插入 271 ms，现在 3 ms）。
- `AOI3D`：与 2D 同构。`UpdateViewer` 靠 stamp 数组做到 O(可见数)，`LodOf(v, id, near, far)` 驱动近/远/剔除渲染，`QueryRadius` 返回有序 id。

broadphase 在 `src/Lib.wang` 里可选：

```wang
w.SetBroadphase(p.BROAD_GRID);   // 默认是 BROAD_SAP
w.SetBroadphaseCell(1.5);        // 0 或负数 = 按场景自动
```

实测（AOT，Apple 芯片，`bench/Spatial.wang`）：

| 场景 | 结果 |
| --- | --- |
| 8k 刚体，r 0.5，1 m 晶格（20³） | 9261 格，build 2 ms，pairs 7 ms，93556 对 |
| 64k 刚体，同晶格（40³） | 68921 格，build 9 ms，pairs 58 ms，789516 对 |
| 八叉树 8k 插入 + 1000 次盒查询 | 插入 3 ms，查询 59 ms（271350 命中） |
| AOI 8k 实体 x 200 观察者，r 6 m | 索引 1 ms，首 tick 19 ms，稳定 22 ms，平均可见 1249 |
| AOI 64k 实体 x 200 观察者，r 6 m | 索引 7 ms，首 tick 30 ms，稳定 33 ms，平均可见 1617 |
| AOI 64k 实体 x 200 观察者，r 20 m | 首 tick 313 ms，稳定 387 ms，平均可见 28922 |

最后一行是诚实的最坏情况：半径覆盖整个关卡意味着人人可见所有人，代价是 `观察者数 x 可见数`（每 tick 约 580 万条可见关系）。AOI 半径要保持紧，或者让 AOI 走比物理更粗的 tick。64k 刚体的网格配对是 58 ms/step，超出 60 Hz 预算，这种密度要减迭代次数，或按关卡分区、只让边界互算。

### 网格宽相的一个细节（`Pad`）

选显式小 cell 时：巨型体（地面、墙）不登记在任何格子里，小体按质心入格。所以巨型体的扫描范围要按「最大的小体 extent」外扩 `Pad` 格 —— 没有外扩，悬在地面上方半格的箱子配不到任何对，会直接穿下去。两套测试都留了回归用例（`ExplicitCellBoxDoesNotFallThrough*`），修复后该场景结果与 SAP 一致。
