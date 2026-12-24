# BlackEngine-Physics（3D）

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

## 求解器设计

步进顺序（教科书序）：`整合速度 → 粗筛 → 求解速度 → 整合位置 → 位置修正 → 休眠更新`。

1. **粗筛** AABB 每步在位置修正后重建，X 轴扫描排序。
2. **精筛** 球/球、球/箱（局部 clamp）、球/平面、箱/平面（最多四个角低于平面）、箱/箱（15 轴 SAT，3+3+9 叉积）。
3. **接触流形** 箱/箱取 B 沿法向**最深的面**，按 0.005 带宽取最多 4 个顶点。改成“B 的顶点是否在 A 内”会在箱体歪几十分之一毫米时丢一半接触点，而两点对角流形允许上箱一边翘一边继续下陷——这正是堆叠自己散架的根因。
4. **速度求解** 8 次迭代、累积并钳制的法向冲量（总冲量只能推开不能拉近）。恢复系数在循环**之前**冻结成目标速度 `Bias = -e·vn0`，循环把 `vn` 推向 `Bias`。在循环内重算 `(1+e)·vn` 的不动点是 `vn = 0`，等于把所有弹跳体悄悄变成完全非弹性。
5. **摩擦** 法向收敛后单独一遍，沿**实时**切向速度，钳制到 `μ·JN`。把摩擦塞进 8 次迭代会把摩擦冲量放大 8 倍、直接炸开堆叠；把切向钉死在固定轴上则侧滑完全没有阻尼。
6. **位置** 移动后分离修正：`max(depth − SLOP, 0)·CORRECTION / 逆质量`。
7. **休眠** 用位移判定（`moved < SLEEP_MOVE` 或够慢，且自旋小，持续 `SLEEP_TIME`）。只按速度阈值永远触发不了：求解器抖动让瞬时速度总在阈值之上。沉睡体只被速度超过 `WAKE_SPEED` 的邻居唤醒。

四元数按 `q += 0.5·ω×q·dt` 积分后归一化；世界→局部用单位四元数旋转矩阵的转置，任意朝向下箱角坐标都精确。

## 基准（native AOT，60 Hz，8 次迭代，300 步）

| 场景 | 刚体 | 接触 | ms/步 |
| --- | --- | --- | --- |
| 3 列 × 3 箱 | 10 | 3 | 0.06 |
| 6 列 × 3 箱 | 19 | 30 | 0.18 |
| 216 球落地静置 | 217 | 196 | 0.31 |
| 512 球落地静置 | 513 | 196 | 1.08 |
| 96 箱 + 96 球 | 193 | 574 | 1.25 |

复现：`wang build-bin -o /tmp/bp bench/Bench.wang && /tmp/bp/blackengine-physics3d`。

## 已知边界（0.1.0）

- 堆叠**3 层稳定**；5 层以上仍会侧滑散架，因为没做接触 warm starting（按特征缓存上一步冲量）。游戏场景够用，搭积木塔不够。
- 形状只有球、箱、无限平面；没有胶囊、网格、三角面。
- 静态对静态直接跳过；没有 CCD，请把速度控制在 `MAX_SPEED`（120 m/s）以内。
- 沉睡体只被接触唤醒，射线命中不会唤醒。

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

MIT 协议。