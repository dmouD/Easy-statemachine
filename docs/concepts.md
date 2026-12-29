# 核心概念与入门导读

[文档首页](index.md) · [Python 教程](python_tutorial.md) · [C++ 教程](cpp_tutorial.md) · [ROS 2 教程](ros2_tutorial.md) · [常见任务与排错](how_to.md) · [接口索引](api.md)

第一次接触状态机，或者分不清“入队”“驱动”“叶子”“深历史”“执行世代”这些词是什么意思？先花 5 分钟看懂本页，再去跑教程或查 API 会轻松得多。

---

## 为什么要用分层状态机

假设你要写一台巡检机器人。一开始逻辑很简单：`if is_moving:`、`if is_charging:`。但很快就会冒出一堆麻烦：

- 机器人正准备拍照时突然低电量，你得在“移动”“拍照”“复核”每个分支里都加一遍 `if battery < 20:`；
- 充完电想回到刚才被打断的那一步继续，你得自己维护 `last_step`、`last_substep` 一堆变量；
- 拍到一半急停切走了，2 秒后相机旧结果突然回来，如果不加防呆，可能把急停状态误切回正常任务。

**状态机**（State Machine）把这些问题拆成两件清楚的事：

- **状态（State）**：描述机器“现在正在干什么”，例如待命 `idle`、移动 `moving`、充电 `charging`。同一时刻，机器人只处于一个明确的当前任务中。
- **事件（Event）与转移规则（Transition）**：描述“刚刚发生了什么”，以及“在当前状态下收到这件事应该去哪”。例如：`idle` 收到 `start` → 去 `moving`。

**分层状态机**（HSM, Hierarchical State Machine）在此基础上允许“大状态套小状态”：把“移动”“拍照”“复核”都装进父状态 `patrol`（巡检）里。这样只需要在 `patrol` 上写**一条**“低电量 → 充电”规则，里面所有子步骤自动共用，还支持“断点续传”。

---

## 父状态、子状态、叶子和路径

把分层状态想象成电脑里的**文件夹**：

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> patrol : start
    state "patrol（复合状态 / 父状态）" as patrol {
        [*] --> moving
        moving --> inspecting : arrived
        state "inspecting（子复合状态）" as inspecting {
            [*] --> capture
            capture --> review : captured
        }
    }
    patrol --> charging : low
    charging --> patrol : full
```

| 术语 | 大白话意思 | 在上面例子里对应什么 |
|---|---|---|
| **复合状态（父状态）** | 装着若干子步骤的“大文件夹”，不能单独停在它自己身上，进入它时会自动往下展开到某个子状态 | `patrol`、`patrol/inspecting` |
| **默认初始子状态** | 第一次打开文件夹时默认先进哪个子项（Python 里叫 `$initial`，C++ 里是 `addCompositeState` 的第二个参数） | `patrol` 默认进 `moving`；`inspecting` 默认进 `capture` |
| **叶子状态（Leaf）** | 最里层、不再拆分的“具体动作”，也就是机器人此刻真正在做的事 | `idle`、`patrol/moving`、`patrol/inspecting/capture`、`patrol/inspecting/review`、`charging` |
| **活跃路径（Path）** | 从最外层一路打开到当前叶子的整条链路。停在 `review` 时，它的祖先 `patrol` 和 `inspecting` **也同时处于活跃状态** | Python：`["patrol", "patrol/inspecting", "patrol/inspecting/review"]`<br>C++ / ROS 2：最前面多一个隐式根节点 `"root"` |
| **事件冒泡（Bubbling）** | 叶子状态自己没写对应事件的规则时，自动向上找父状态、祖父状态有没有写 | `review` 没写 `low` 规则 → 往上找 `inspecting` 也没有 → 找到 `patrol` 的 `low -> charging` |
| **全局规则（`"*"`）** | 无论现在在哪个状态都生效的最高优先规则（如急停） | `"*"` 收到 `emergency` / `ev.estop` → 跳去 `estop` |

### 四个顺序口诀（记住了就不会对日志顺序困惑）

1. **进门从外到内（父 → 子）**：像进家门一样，先开大门 `patrol`，再进房间 `inspecting`，最后到工位 `review`。
2. **出门从内到外（子 → 父）**：先收拾工位 `review`，再出房间 `inspecting`，最后锁大门 `patrol`。
3. **周期更新从外到内（父 → 子）**：每次 `tick()` 先跑父状态的 `update`（例如统一检查电量），再跑子状态的 `update`。
4. **事件匹配先全局再冒泡**：先看全局规则 `"*"` → 再从当前叶子往父状态逐级查找（C++ 内部自动生成的成功/失败/超时事件则从产生它的那一层开始向上冒泡）。

---

## 信箱与调度员：入队和驱动的区别

这是新手最容易卡住的第一个概念：**状态机不会自己偷偷开后台线程去轮询事件**。把它想象成**信箱 + 调度员**：

```mermaid
flowchart LR
    P["外部代码 / 其他线程<br/>post / postEvent / PostEvent"] -- "只负责投信" --> Q["事件队列（信箱）<br/>按优先级排队"]
    Q -- "拆信并执行转移" --> D["驱动调用（调度员）<br/>process_events / processEvents / tick"]
    D --> S["状态变化<br/>onExit → onEnter"]
```

| 动作 | 像生活中的什么 | 什么时候状态会真的变 |
|---|---|---|
| **只入队**：Python `post()` / C++ `postEvent()` / ROS `PostEvent` | **把信投进信箱**，马上拿到回执“信收到了” | **此刻事件还没处理！** 前提是状态机已启动（Python 未启动时首次 `post()` 会先自动进入初始状态，C++/ROS 未启动会返回 `NotStarted`） |
| **只拆信**：Python `process_events()` / C++ `processEvents()` | **把信箱里的信依次拆开处理** | 立即按规则切换状态；但**不会**跑 `update`、**不会**检查超时或收后台动作结果 |
| **全套巡检**：Python `tick()` / C++ `tick()` | **调度员巡检一圈**：先拆信 → 检查超时、后台动作并跑 `update` → 再把刚产生的新信拆完 | 适合主循环或定时器（如 20 Hz）持续调用 |
| **一步到位**：Python `send()` | **投信 + 马上拆信**（仅 Python 提供的便捷写法） | 调用返回时这一批事件已经处理完了，直接返回最新叶子状态 |
| **ROS 2 桥接器** | **自带自动定时巡检员**（默认 20 Hz 墙钟定时器） | 调用 `~/post_event` 入队后，最多等约 50 ms 就会被自动消费 |

> 更多驱动场景对照见 [选择驱动方式](how_to.md#选择驱动方式)；发了事件却没跳转时，按 [事件没有改变状态](how_to.md#事件没有改变状态) 逐条核对。

---

## 回调、守卫与后台动作的分工

新手常犯的错误是把 `sleep()`、网络请求或阻塞等待直接写进 `enter`、`update` 或 `guard` 里——这样会把整台状态机卡住，连急停事件都来不及处理。记住下面这张“岗位分工表”：

| 岗位 | 对应接口 | 应该放什么代码 | 千万别放什么 |
|---|---|---|---|
| **守卫（Guard）** | Python `on(..., guard=...)`<br>C++ `GuardFn` | **瞬间、只读**的是非判断，比如“电量 > 20 吗？”、“置信度 >= 0.9 吗？”，返回 `bool` | 别在这里发硬件指令、改关键状态或做耗时操作 |
| **进入 / 退出回调** | Python `@sm.enter` / `@sm.exit`<br>C++ `onEnter` / `onExit` | 进门初始化（保存参数、清零计数）与出门收尾（发停车信号、释放句柄） | 别在这里长时间 `sleep` 或死等结果；也别在这里递归调 `send()`/`tick()` |
| **周期更新** | Python `@sm.update`<br>C++ `onUpdate` | 每次 `tick()` 快速看一眼进度或传感器；条件满足就返回事件名（Python）或 `UpdateResult::Succeeded/Failed`（C++） | 别写阻塞循环；慢操作请扔给后台 |
| **耗时 / 异步任务** | Python `@sm.action`<br>C++ 工作线程 + `postEventIfCurrent`<br>ROS 2 `RosActionState` / `RosServiceState` | 导航、拍照识别、机械臂运动、RPC/HTTP 调用等耗时工作；Python `@sm.action` 内置超时、重试与取消，C++ / ROS 2 通过状态图（如 `onFail → recovery`）与取消信号配合处理 | 别忘了响应取消信号（`ctx.cancelled` / `CancelToken`），避免离开状态后硬件还在乱动 |

---

## 历史模式：断点续传

还是刚才的巡检例子：机器人在 `patrol/inspecting/review`（正在复核照片）时低电量去 `charging`。充满电后回到 `patrol`，三种历史模式就像游戏的三种读档方式：

| 历史模式 | 大白话比喻 | 回到 `patrol` 后进入哪里 | 适合什么场景 |
|---|---|---|---|
| `none` / `HistoryMode::None`（默认） | **不存档，重开一局** | `patrol/moving`（从头出发） | 中断后必须全部重做的流程 |
| `shallow` / `HistoryMode::Shallow` | **只记当前大关卡** | `patrol/inspecting/capture`（回到检查阶段，再按 `inspecting` 自身入口展开；前提是 `inspecting` 未开启历史） | 回到大阶段但子流程要重新校验 |
| `deep` / `HistoryMode::Deep` | **精确存档，原位续传** | `patrol/inspecting/review`（直接接着复核） | 巡检、多步装配等希望中断后原地继续的任务 |

> **两个新手必知细节**：
>
> 1. **历史只记住“状态路径”，不保存业务数据**。目标点、照片路径、航点序号要自己放在共享数据（Python `sm.data` / C++ 根黑板 `ctx.blackboard()`）里。
> 2. **`stop()` 会保留历史，`reset()` 才会清空历史**。想停机后再启动从头来过，先调 `reset()` 再 `start()`。
>
> 想亲眼运行对比三种结果，见 [回充后恢复巡检](python_tutorial.md#回充后恢复巡检) 或 [C++ 恢复巡检](cpp_tutorial.md#恢复巡检)。

---

## 数据存哪里：参数、黑板与共享字典

状态机里最容易搞混的是**这次事件带来的参数**和**跨状态共享的数据**：

| 数据角色 | 生命周期 | Python 写法 | C++ 写法 | ROS 2 写法 |
|---|---|---|---|---|
| **本次事件参数**（一次性纸条） | 只在触发本次转移的守卫/进入/退出回调里有效；下次别的事件进来就没有了 | `sm.send("go", target="A点")`<br>回调里读 `ctx.params["target"]` | `Event::make(..., payload)`<br>回调里读 `ctx.triggerEvent()->payload` | `PostEvent` / `SwitchTask` / `ExecuteTask` 的 `params`（`KeyValue[]`）→ 核心同样从 `ctx.triggerEvent()->payload` 读 |
| **状态局部数据**（本房间草稿纸） | 进入状态时新发一份，退出状态自动销毁；查不到会自动往父状态和全局找 | 无单独局部黑板（可用普通闭包变量或写入 `ctx.data`） | `ctx.localBlackboard()`（默认 `isolate_local_blackboard = true`） | 同 C++ 核心 |
| **跨状态共享数据**（公共白板） | 整台机器共享，**`stop()` 和 `reset()` 都不会自动清空它** | `sm.data` 与 `ctx.data` 是同一个字典 | `sm->blackboard()` / `ctx.blackboard()`（根黑板） | 同 C++ 根黑板，可通过 `~/get_status`（`include_blackboard: true`）查看摘要 |

> 详细对比与常见坑（例如 C++ 黑板存字符串字面量要写 `set<std::string>`），见 [数据放在哪里：参数、黑板与重置影响](how_to.md#数据放在哪里参数黑板与重置影响)。

---

## 直接切换、抢占与执行世代

### 什么时候发事件，什么时候直接切任务？

- **按流程走 → 发事件**（Python `send`/`post`，C++ `postEvent`，ROS `PostEvent`）：由状态图里连好的边决定能不能跳、跳去哪，最安全、最易维护。
- **总控点名切换 → 直接切任务**（Python `switch`/`force`，C++ `switchTask`/`switchTaskAsync`，ROS `SwitchTask`）：直接指明要跳去哪个已注册的状态，不用在图里把所有状态两两连线。
- **点名执行并等它干完 → ROS `ExecuteTask`**：发起切换后持续监控目标状态，汇报进度，直到目标通过 `onDone` 正常退出（`SUCCEEDED`）、失败/超时/被抢占退出（`ABORTED`）或被取消（`CANCELED`）。

### 什么是“抢占（Preempt）”？

机器人正在干活（比如正往前开），上层突然要求“立刻去充电”。怎么打断当前任务，就是**抢占策略**：

- **忙就拒绝（C++ / ROS `RejectIfBusy`）**：如果当前任务正在运行（`Running`）或正在异步清理，直接礼貌回绝，不打断。
- **礼貌打断 / 协作抢占（C++ / ROS `Graceful`；Python `switch`）**：以高优先级（`High`）切换。在 C++ / ROS 中会先检查拦截器与 `isPreemptable()`，允许后触发取消信号（`CancelToken`）并等待旧状态完成异步收尾（最多等到 `preempt_timeout` 兜底）；Python 层未暴露异步清理钩子，因此 `switch()` 总是立刻切出并向后台 `@sm.action` 发出取消信号。
- **立刻强切（C++ / ROS `ForceImmediate`；Python `force`）**：紧急情况专用（如急停/碰撞保护）。以最高优先级（`Critical`）调度，队列满时可挤掉较低优先级事件；在 C++ / ROS 中会跳过拦截器、`isPreemptable()`、忙检查和异步收尾等待，立刻退出并切换。

### 什么是“执行世代（Epoch）”？

每进入一个状态一次，引擎就会发一张递增且永不重复的**号码牌（`epoch`）**。

假设机器人第 1 次进入 `scan` 领到 **5 号牌**，启动了一个 3 秒的识别任务。1 秒后被切走，紧接着又重新进入 `scan` 领到了 **6 号牌**。又过了 2 秒，5 号牌的旧结果迟到了——如果只看状态名，现在也叫 `scan`，就会把旧结果错当成新结果！有了世代号后，引擎核对发现“5 号牌早已作废”，直接丢弃旧事件，彻底避免串扰。

- Python 的 `@sm.action`、`@sm.update` 返回事件名、`sm.timeout` **已经自动帮你绑定了世代号**；
- C++ 手写后台线程回调时，用 `ctx.postEventIfCurrent(enter_epoch, ...)` 就能享受同样的双重核验保护；
- ROS 2 的 `RosActionState` 和 `RosServiceState` **已经内置世代号隔离**。

---

## 三条路线怎么选

| 你的情况 | 推荐入口 | 为什么选它 | 直达教程 |
|---|---|---|---|
| **纯新手想先体验状态机**，或者项目用 Python 写上层逻辑 | **Python · `easy_sm`** | `pip install easy-statemachine` 10 秒装好，不用配 CMake 和 ROS，自带后台动作、重试、超时和离线回放 | [Python 实战教程](python_tutorial.md) |
| **嵌入式 / 工业控制 / 纯 C++ 项目**，不依赖 ROS | **C++ · `easy_sm_core`** | 纯 C++14 零外部依赖，CMake 一行链接，完整掌控黑板、转移语义、拦截器与两阶段抢占 | [C++ 入门教程](cpp_tutorial.md) |
| **ROS 2 Jazzy 机器人系统**，要对接 Nav2、话题、服务或 Action | **ROS 2 · `easy_sm_ros`** | 自带桥接节点与 7 个现成 ROS 端点，开箱支持 `use_sim_time`、外部 Action 协作取消（示例提供 Nav2 导航）与 `LifecycleNode` | [ROS 2 入门教程](ros2_tutorial.md) |

准备好动手了吗？点上面对应入口的教程，5 分钟就能跑通第一个会动的状态机。
