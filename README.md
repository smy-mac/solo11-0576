# 双坠刻度 · 无人曳引缩尺台

`twinlift` 是使用 Python 3.11+ 标准库和 SQLite 的离线合成教学台。轿体与配重各自向下为正，坐标零为上挡。所有数值采用此台定义的精确有理数。两个重物都用等效点质量，三个独立台与联合台共用正式演算函数。

## 运行

在仓根执行以下命令。`-B` 让 Python 无需写入字节码缓存。数据库及临时输入位于系统临时目录。

```sh
work=$(mktemp -d)
python3 -B -m twinlift --help
python3 -B -m twinlift --db "$work/bench.db" init
python3 -B -m twinlift --db "$work/bench.db" demo
python3 -B -m twinlift --db "$work/bench.db" demo
python3 -B -m twinlift --db "$work/bench.db" show --scene gamma-short
python3 -B -m twinlift --db "$work/bench.db" audit --scene gamma-short
python3 -B -m twinlift.recheck
python3 -B -m unittest discover -s tests -v
```

[公开夹具](fixtures/benches.json) 包含每个台架的正反案例，以及联合台甲、乙、丙各自的对照、故障与恢复。`demo` 逐笔提交，包括丙的提交前中断、重开、重投，校验回执和账本。可用下列方式独立提交绳槽台的公开正常事件。

```sh
python3 -B - "$work" <<'PY'
import json
import sys
from pathlib import Path

work = Path(sys.argv[1])
cases = json.loads(Path('fixtures/benches.json').read_text())
case = next(case for case in cases if case['seed']['scene'] == 'rope-grip')
seed = case['seed']
event = dict(scene=seed['scene'], key='grip', expected_version=0, expected_tick=0,
             **case['events'][0]['data'])
(work/'seed.json').write_text(json.dumps(seed))
(work/'event.json').write_text(json.dumps(event))
PY
python3 -B -m twinlift --db "$work/rope.db" init --seed "$work/seed.json"
python3 -B -m twinlift --db "$work/rope.db" rope --input "$work/event.json"
python3 -B -m twinlift --db "$work/rope.db" show --scene rope-grip
```

其余写命令均从仓根执行 `python3 -B -m twinlift --db DB 命令 --input FILE`。`init --seed FILE` 建场，`init` 单独执行只建库。`show --scene ID` 读当前状态与按版本排序的事件、分录，`audit --scene ID` 在独立临时库重放并核对回执、分录和最终实体。`python3 -B -m twinlift.recheck --fixtures FILE` 可以对同格式的公开工作表定位数值差异。

## 输入

种子顶层包含 `scene,mode,rule_version,seed`，规则版本为 JSON 整数 `1`。四模式的 `seed` 严格按下表取字段。

| 模式 | 字段与含义 |
| --- | --- |
| `rope` | `r` 握持倍率，`eC,eW` 初始伸长 |
| `bodies` | `mC,mW` 质量，`xC,xW` 初始坐标，`B` 轿体下界，`H` 配重下界，`b` 制动减速度 |
| `safety` | `V` 限速阈值，`L` 缓冲行程，`F` 缓冲阻力 |
| `joint` | 上述三组，联合轿体下界的 `B` 表示缓冲接触点；可选整数 `shared_brake∈[1,4]`，登记后两体共用每拍总档数，缺省仍按 `b` 办理 |

质量为 `[1,20] kg` 的整数。`B,H` 在 `[1,20] m`，初始 `0<xC<B`、`0<xW<H`，`r` 在 `[1,8]`、初始伸长在 `[0,20] m`。`L∈(0,4] m`、`b∈(0,4] m/s²`、`V∈(0,4] m/s`、`F∈(0,20] N`。速度、累计滑移、压缩、耗能、版本与拍从零开始。数值写 JSON 整数或最简分数串，分母最多 1000，整值以整数表示。质量和版本、拍号只用 JSON 整数。拒绝重复键、浮点、非有限数、额外字段、缺字段和作为数值的布尔。标识为 1–64 个 ASCII 字母、数字、下划线或连字符。

所有写事件必填 `scene,key,expected_version,expected_tick`。版本每笔成功提交加一，`rope,bodies,safety,step,advance` 每次成功另消耗一物理拍。版本和拍号是提交前的期望值，同场最多 256 笔。

| 命令 | 模式 | 其余字段与用法 |
| --- | --- | --- |
| `rope` | rope | `mC,mW,u,q,dC,dW`，两侧实位移各在 `[-20,20] m` |
| `bodies` | bodies | `action=drive` 与 `TC,TW∈[0,100] N`，或仅 `action=brake` |
| `safety` | safety | `mC,vC,vW,contact`，两侧有向速度各在 `[-20,20] m/s`，`contact` 必须为布尔，接触时 `vC>0` |
| `safety-release` | safety | 最近样本无接触且两侧静止，有锁存或压缩可回缩并解除独立锁存 |
| `step` | joint | `u∈[-8,8] N`、`q∈[-4,4] m`，同样适用 `rope` |
| `trip` | joint | 运行中手动锁存并保留速度 |
| `advance` | joint | 制动中推进一拍 |
| `load` | joint | `mC,mW`，静止换载并要求重设 |
| `jog` | joint | `xC` 把压住缓冲的轿体移至内部，或 `axis,x` 将位于硬挡且缓冲已回缩的一侧移至对应内部 |
| `release` | joint | 轿体离开缓冲后回缩缓冲芯 |
| `reindex` | joint | `aC,aW`，各在零与对应当前坐标之间，伸长更新为坐标减基准 |
| `probe` | joint | 缓冲回缩、双体静止且严格内部、无需重设，用零驱动试算签发当前版本凭据 |
| `reset` | joint | 同故障代且绑定当前版本的凭据有效时解锁 |

## 演算与状态

每拍 `dt=1 s`，教学重力 `g=1 m/s²`，伸长系数 `k=1 N/m`。绳槽需求为 `RC=max(1,mC*g+k*eC+u)`、`RW=max(1,mW*g+k*eW-u)`，两侧实传为各需求与 `r*min(RC,RW)` 的较小值。需求张力差减实际张力差得到 `G`。`G=0` 握持、实送 `t=q`，`G>0` 失持、实送零、联合台要求重设。累计滑移每拍增加 `|q-t|+G*(1 m/N)`。实位差用于 `eC'=max(0,eC+dC-t)` 与 `eW'=max(0,eW+dW+t)`。制动拍实送零、累计滑移保留。计算状态可以超过种子和外部输入边界。

驱动候选逐侧使用 `v*=v+(g-T/m)*dt`，制动候选为 `sgn(v)*max(0,|v|-b*dt)`，两者均用 `x*=x+v*dt`。朝挡边运动且恰好触及或越过硬挡时实位截到挡位、该侧速度归零、候选动能全额计入硬挡耗散。零速度停在挡位时没有新碰撞。联合台先用驱动候选判断 `|v*|≥V`，然后办边界保护，最后反馈实际位移到绳段。

联合轿体 `vC*>0` 且 `xC*≥B` 时接触缓冲。以 `K=mC*(vC*)²/2` 计算候选动能，增压 `h=min(L-c,K/F)`，实位为 `B+c+h`，实速归零。`E_buffer=F*h`、`E_end=K-E_buffer`，两者精确相加为 `K`。余能大于零记录端挡，恰好吸尽剩余行程且余能为零只记录接触。独立保护台采用外给样本判接触，继续使用剩余行程。驱动、制动与搬移是外加工况，能量核算针对每次碰撞分配。

联合台起于 `RUNNING`。限速、接触、硬挡及手动停机开启故障代，同拍保存所有触发原因。仍有速度则为 `BRAKING`，双体静止后为 `HELD`。后续制动触边仍归同代。维修与复测只在 `HELD` 进行。搬移保留旧伸长、压缩及零速，回缩保留累计耗能，重设保留累计滑移。复测须握持且候选双速归零。凭据记试算张力、实位、故障代与提交版本，后续写事件使旧凭据失效。成功解锁消费凭据，历史回执仍可查询。

### 共用制动档（`shared_brake`）

仅 `joint` 种子可带可选整数 `shared_brake`（1–4），表示每个制动拍两体可分配的总档数；不登记的场景完全沿用每侧各自的 `b` 制动候选。登记后，每侧每拍分到非负整数档 `k`，每档把该侧有向速度的绝对值减 1、减到零即止（`|v'|=max(0,|v|-k)`），静止侧不分档；本拍按减速后的有向速度 `x'=x+v'` 走完，两侧档数之和不得超过总额。一张分档表最多六个制动拍，表中每一拍走完时两侧都必须严格位于各自行程内部（`0<x_C<B`、`0<x_W<H`），最终双体静止；触及硬挡或缓冲后归零不算停稳。

`step` 仍先按原联合台规则算张力、驱动候选与实绩；但在共用场景提交前增加两道只读校验：驱动候选本身必须严格在行程内部，再从本拍将入账的位置与速度求一张可走完的分档表。任一不成立即整拍退回，事务回滚使绳段、锁存、版本与拍号均不变（例如起点 `9/2`、`B=H=10`、`m=2`、`e=4`、`V=3`、额度 1 时，首报 `u=q=0` 到 `(5/2,-2)` 后不存在六拍内的安全表，第 0 拍即拒）。手动 `trip`，或驱动拍触发原有限速保护时，才从当时真正入账的位置和速度求解并把确定的分档表与故障代一同存入 `state.joint.shared_plan`；此后每次 `advance` 只兑现表中的下一行，表末双体静止即进入 `HELD`。制动拍仍经 `bodies.realize` 取实位移并照常交给 `rope.feedback` 更新两段伸长，制动实送为零。

求解与兑现算术在 `twinlift/shared_brake.py`：搜索是带记忆化的完整枚举，选定原则为**轿体优先（car-first）**——每拍在所有仍能在剩余拍数内走完全程的分配行中，按 `(-kC,-kW)` 取第一可行行，即先让轿体拿到尽可能多的有效档、使轿体制动位移最小，剩余额度再给配重；报拍人不需要也不能选择策略。对称例 `x=(3,3),v=(-2,-2)`、额度 2 下，该原则选定 `[[2,0],[0,2]]`：轿体首拍即停在 `3`，配重次拍停在 `1`，最终 `(x_C,x_W)=(3,1)`、伸长 `(2,0)`，检修标记 `aC=3,aW=1` 可被 `reindex` 接受并清零伸长，随后 `probe`、`reset` 照常。另一种均摊安排 `[[1,1],[1,1]]` 同样无触挡停稳但终于 `(2,2)`、伸长 `(1,1)`，同一组标记会因 `aC>x_C` 被拒；该备选仅由测试核验，不会被实现选中。`show` 的事件回执与 `shared_brake` 分录列出预算、整表、已兑现序号和每拍实际档数；重投已提交的 `advance`（或 `trip`）按键返回旧回执，不多走一拍；`audit` 从原报文重放并确定性复算同一张表、实绩与最终状态。

## 持久化与返回

SQLite 启用外键、WAL 和 3 秒忙等待。正常写入在 `BEGIN IMMEDIATE` 内按场景及键查重，之后校验修订、模式与业务条件，当前实体和回执、分录一起提交。相同键与规范内容返回旧回执，改文报冲突。相同规范种子可以重新投递。物理故障会正常入账。`store.write(..., before_commit=callback)` 可在提交前模拟失败，异常沿服务调用传播并回滚。审计从只读快照取输入，在临时库复演后报告首个差异。

| 退出码 | 含义及常见错误 |
| --- | --- |
| 0 | 正常返回，含已入账的物理故障 |
| 2 | `INPUT`、`RULE`、`MODE`、`NOT_FOUND`、`SEED_CONFLICT`、`KEY_CONFLICT`、`VERSION_CONFLICT`、`TICK_CONFLICT`、`LIMIT`、`PRECONDITION`、`AUDIT_DIFFERENCE` 或 `FIXTURE` |
| 3 | `STORAGE`，数据库或事务失败 |

写入回执含 `scene,version,tick,operation,result,reasons`。失败响应含 `error,blocker` 及可取得的版本，审计差异另含 `field`。`show` 列出拍首、候选、实绩、能量、分侧伸长、维修与凭据。

## 首版边界

1. 轿体载荷位置与偏心支承。首版每体只保存中心等效质量。
2. 多根绳分载与独立松弛。首版每侧为一段等效绳。
3. 轮槽磨耗与按槽换件。首版握持倍率固定于种子。
4. 缓冲分段阻力与卸载回程滞留。首版恒阻吸能并经显式维修回缩。
5. 限速多拍确认和丢样。首版直接使用当拍候选速度。
6. 井道导向与侧向卡滞。首版仅演进各自的竖向坐标。
7. 配重端独立缓冲和回缩。首版配重端为硬挡。
8. 绳弹性停放时效。首版伸长仅由实位、送绳与重设更新。
