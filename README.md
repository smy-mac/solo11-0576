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
python3 -B -m unittest tests.test_tether -v
```

`tests/test_tether.py` 用标准库 `unittest` 经 `store.write` 现有写入入口办理系带课目的三组公开参数（同刻接触的固定顺序原则、`span=2` 先拉紧、阈值拉断与重开续办），并经 `store.show` 核对历次回执/台账/实体、经 `store.audit` 重放；其中 CLI 子用例以独立进程完成建场、`step`、关库重开后的 `advance`、`show` 与 `audit`。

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
| `joint` | 上述三组，联合轿体下界的 `B` 表示缓冲接触点；可选填 `tether` 课目块 |

`joint` 种子的 `tether` 为可选对象，严格只含 `span` 与 `break_impulse`，均为正的精确有理数（整数或分母不超过 1000 的最简分数串）。`span` 是试验系带允许的最大相对距离，系带松紧只看 `xW-xC`：建场时必须 `xW-xC <= span`，等号表示建场即拉直；`break_impulse` 是拉断冲量阈值，结算所需冲量严格超过它才断带，恰好相等仍完好。系带状态 `broken` 持久化在实体表中，断带持续到本场结束；不含 `tether` 的旧场与新场完全沿用原来的整秒候选结算。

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

启用 `tether` 的联合场改由 `twinlift/tether.py` 做分段精确有理数碰撞求解，但拍首速度更新仍只调用 `twinlift/bodies.py` 的同一规则（`step` 用拍首曳引张力，`advance` 用制动候选），更新后的速度视为本秒首次接触前的匀速。求解器逐段用有理数求最早事件时刻：轿体碰上挡 `x=0`、配重碰下挡 `x=H` 的无反弹硬挡（冲量只朝行程内、该侧速度归零、耗能为碰撞前动能），或系带在 `xW-xC=span` 处拉紧；拍首已贴边且朝约束外运动（时刻 0）与恰好在拍末到达的接触都在当前拍办理。每次冲量后用剩余时间和新速度重新扫描，因此同拍多次接触、冲量后重新闭合都按序处理。系带拉紧时先按完好约束求所需拉力冲量 `J=rel/(1/mC+1/mW)`（`rel=vW-vC`，冲量在 C 上 `+J`、W 上 `-J` 等大反向），完全非弹性捕获后相对速度为零，实际耗能 `E_t=J*rel/2`；`J>break_impulse` 时从接触瞬间撤掉系带，断带当拍及以后不再结算系带冲量与耗能，超限试算只作为断带依据留在接触记录的 `required_impulse` 中，回执、台账与账目只记最终兑现结果。恰好等于阈值仍完好。完好系带只传拉力：双方靠近使 `xW-xC<span` 后即恢复松弛，之后可再次拉紧。同刻接触的处理原则由实现固定为**先结算全部同刻硬挡，再用硬挡后的速度结算系带，然后重新判断接触是否闭合**；因此公开组 `span=9/4、break_impulse=5/4、起点(1/4,2)、u=1,q=0` 在半秒同时触上挡与拉紧时，硬挡冲量 1、耗能 `1/4`，系带冲量 `1/2`、耗能 `1/8`，双体以 `1/4` 同行走到 `(1/8,19/8)` 并进入 `BRAKING`，下一笔 `advance` 到 `(1/4,5/2)`，首拍配重侧曳引绳伸长为 `3/8`。若分段实迹在任一时刻到达轿体缓冲点 `B`，该拍整体退回：服务以 `RULE` 拒绝写入并回滚事务，版本、拍号、位置、系带状态与账目全部保持拍首原样。系带场不做缓冲压缩；`jog` 维修同样检查仍完好系带的 `xW-xC<=span`，越界以 `PRECONDITION` 拒绝且不改动状态。限速仍只看拍首驱动候选速度 `|v*|≥V`；仅系带单独拉紧且完好不开启故障代，仍为 `RUNNING`（即使双体被系带截停）；实际硬挡、超速或拉断才按拍末双体速度进入 `BRAKING`（仍有速度）或 `HELD`（双体静止），并沿用同一故障代追加规则。拍末最终实位位移照常送入 `rope.feedback` 更新两段曳引绳伸长，拍首算出的张力与实送量仍用于该拍。

联合台起于 `RUNNING`。限速、接触、硬挡及手动停机开启故障代，同拍保存所有触发原因。仍有速度则为 `BRAKING`，双体静止后为 `HELD`。后续制动触边仍归同代。维修与复测只在 `HELD` 进行。搬移保留旧伸长、压缩及零速，回缩保留累计耗能，重设保留累计滑移。复测须握持且候选双速归零。凭据记试算张力、实位、故障代与提交版本，后续写事件使旧凭据失效。成功解锁消费凭据，历史回执仍可查询。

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
