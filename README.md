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
| `joint` | 上述三组，联合轿体下界的 `B` 表示缓冲接触点 |

质量为 `[1,20] kg` 的整数。`B,H` 在 `[1,20] m`，初始 `0<xC<B`、`0<xW<H`，`r` 在 `[1,8]`、初始伸长在 `[0,20] m`。`L∈(0,4] m`、`b∈(0,4] m/s²`、`V∈(0,4] m/s`、`F∈(0,20] N`。速度、累计滑移、压缩、耗能、版本与拍从零开始。数值写 JSON 整数或最简分数串，分母最多 1000，整值以整数表示。质量和版本、拍号只用 JSON 整数。拒绝重复键、浮点、非有限数、额外字段、缺字段和作为数值的布尔。标识为 1–64 个 ASCII 字母、数字、下划线或连字符。

所有写事件必填 `scene,key,expected_version,expected_tick`。版本每笔成功提交加一，`rope,bodies,safety,step,advance` 每次成功另消耗一物理拍。版本和拍号是提交前的期望值，同场最多 256 笔。

| 命令 | 模式 | 其余字段与用法 |
| --- | --- | --- |
| `rope` | rope | `mC,mW,u,q,dC,dW`，两侧实位移各在 `[-20,20] m` |
| `bodies` | bodies | `action=drive` 与 `TC,TW∈[0,100] N`，或仅 `action=brake` |
| `safety` | safety | `mC,vC,vW,contact`，两侧有向速度各在 `[-20,20] m/s`，`contact` 必须为布尔，接触时 `vC>0` |
| `safety-release` | safety | 最近样本无接触且两侧静止，有锁存或压缩可回缩并解除独立锁存 |
| `step` | joint | `u∈[-8,8] N`、`q∈[-4,4] m`，同样适用 `rope`；可选闭区间 `u_range=[lo,hi]`（端点沿用 `u` 的整数/最简分数串格式与 `[-8,8]` 范围，且 `lo≤u≤hi`、`lo≤hi`），带区间时走下文的自洽区间结算 |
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

### 带 `u_range` 的自洽区间拍（`twinlift/coupled.py`）

普通 `step` 仍按拍首伸长算张力与实送、再用张力求运动和位移、最后反馈更新伸长，旧账与既有夹具不变。`step` 报文带可选 `u_range` 时改用新结算：报文中的 `u` 是区间内的标称指令值，区间表示驱动指令的误差范围。

新结算仍用等效两段绳与现有牵引、运动、伸长规则，但本拍用于判断握持的伸长必须等于按本拍**实位移、实送量**更新后的伸长。求解时枚举全部离散分段工况（两侧需求的 `max(1,…)` 地板、伸长反馈的 `max(0,…)` 地板、握持/失持支、哪一侧是绳槽最小需求），在 `Fraction` 有理数域解出同一组内的张力、实送、候选速度、位移与更新伸长，并回代 `rope.traction` 与 `rope.feedback` 的同一公式校验。课目只接纳双体拍末严格满足 `0<xC< B`、`0<xW<H` 的解；触挡、接触缓冲或截位都不算另一种解。

覆盖判定是穷尽的精确分区：收集所有分段边界（需求地板切换、伸长地板切换、握持锥 `Dmax=r·Dmin`、行程两端、`|v|=V` 及速度变号点）作为有理临界点，把闭区间切成单元格；每个单元格取中点枚举全部工况（单元格内各工况有效性与速度符号恒定），每个临界点再直接枚举。区间端点都有解不证明中间有解；沿拍首牵引反复更新到某个稳定点也不能排除另一支送绳结果；等号与仅单点成立的情形一律按精确有理数结算。区间内每个指令值都至少有一组解时才办理；否则整拍退回，错误码 `RULE`，响应给出一个缺解指令值 `missing_u`（及其文本 `missing_u_text`、分区点），原修订、拍号、事件与账目随事务回滚保持原样，同一键可在同期望值下改报。

办理时只把**标称指令下选定的一组**写成实绩：实送、更新伸长、滑移累计与失持重设要求都随这组结算，并经既有 `bodies.realize` 与 `rope.feedback` 落账。入账原则固定为 `COMMAND_FIRST`：标称点优先选兑现送绳指令 `q` 的握持组（`delivered=q`）；同优先级并列时取最快侧速度绝对值最小者，再按有理字段的规范顺序稳定选取，报拍人无需另选合同。回执 `result.interval.policy="COMMAND_FIRST"` 与 `selected` 标明采用组，`nominal_candidates` 列出标称点的全部成立组（含未采用的另一支）。

保护扫描覆盖整个区间的全部成立组：任一侧在任一指令值的任一解中候选速度满足 `|v|≥V`（等号计入），该侧即在 `reasons` 与 `interval.overspeed` 记 `OVERSPEED`，并在 `interval.protection` 给出可复算的指令值 `u`、`speed` 和完整 `solution`（含张力、伸长、速度、位置）。触发后仍走既有 `lock` 流程，`BRAKING` 或 `HELD` 只由实际入账组的两体速度决定。区间分析块同时写入事件回执与 `interval` 台账行，`show` 可查，`audit` 从原报文在独立临时库复算并逐字段核对。

规定教学种子（`mC=mW=2`、`xC=xW=5`、`B=H=10`、`b=L=F=r=1`）下：初始伸长 `(eC,eW)=(0,2)`、`V=1/3`、`u=0`、`u_range=[-1/4,1/4]`、`q=-1` 时，`COMMAND_FIRST` 选中标称握持组：实送 `-1`，两侧更新伸长均为 `2/3`，两体速度均为 `-1/3`、拍末位置 `14/3`；区间扫描在标称单点以等号 `|v|=V` 记两侧超速（两端失持解速度仅 `1/12` 与 `-1/8`），入账为 `BRAKING`；重开后实办一次 `advance`，两体以制动减速度在 `14/3` 静止并进入 `HELD`，首拍实送与伸长仍可查。若初始伸长改为 `(0,0)` 并改报 `q=1`，两端各有失持解而 `u=0` 无自洽解，正式退回并指向 `u=0`，查询仍在第 0 拍；同一待执行拍改报 `q=0` 即入账为静止握持组且两侧均无超速。第一组种子只把 `V` 提到 `1/2` 时，同一 `q=-1` 报文正常推进、不触发保护，多解本身不等于超速。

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
