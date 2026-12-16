# CAN发送路径：阻塞复现及后续接入范围

## 阻塞复现阶段（2026-11-16历史记录）

`CANSocket`创建阻塞描述符，仅设置接收超时，没有发送超时。旧 `write_raw_frame` / `write_can_frame` / `write_canfd_frame` 调用 `write()`。接收已有帧数/协作预算，并不限制发送等待，也不能据此证明完整控制周期满足4 ms。

只替换构造、使用真实阻塞AF_UNIX datagram描述符，调用已安装epoch SDK的三个实际发送方法。先用MSG_DONTWAIT填满队列，再在子进程执行旧方法：三者在50 ms观察窗口内均未返回，父进程排空对端后约66–67 ms返回成功。结果在[原始JSON](../../docs/torque_guard_evidence/transmit_audit_20261116/blocked_send_probe.json)，复现源码同目录。进程有观察/退出看门狗，未打开PF_CAN或CAN接口。

**这证明旧API不保证在队列背压下及时返回，不证明真实SocketCAN具有相同排队阈值/延迟，也不证明历史37 ms周期或J7抖动的成因。** 当前无真机队列拥塞或丢发证据，不能将可能路径写成已确定原因。

## 已实现的SDK基础API

独立SDK候选 `install_guard_tx` 新增非虚方法，不增加既有类成员或改变虚表：

```cpp
ssize_t CANSocket::try_write_raw_frame(const void* buffer, size_t size);
bool CANSocket::try_write_can_frame(const can_frame& frame);
bool CANSocket::try_write_canfd_frame(const canfd_frame& frame);
```

单次 `send(MSG_DONTWAIT | MSG_NOSIGNAL)`，不等待发送队列空间，不重试、不记录日志、不在用户态缓存失败命令、不改变描述符模式。raw返回系统调用结果；bool要求完整帧长度。无效描述符返回EBADF；其他失败保留系统调用errno。EAGAIN/EWOULDBLOCK、ENOBUFS、EINTR等均不是成功。成功只代表本地socket接受，不代表总线发送完成或电机执行。调度/内核调用仍可能耗时，不是硬实时保证。

SDK基础阶段保留旧发送API及生产硬件调用，尚未把新API接入控制周期；仅加载 `install_guard_tx` 不改变硬件发送。后续生产接入状态见本文末尾的 `install_guard_cycle_tx`。

SDK6个CTest入口通过，包括新增真实本地数据报测试：经典CAN/FD/raw字节不变，阻塞描述符队列满立即失败，多次失败没有隐式延后重发，排空后只有新请求被接受，断开对端和无效描述符失败；测试3 s看门狗、CTest5 s期限防止退化后挂死。最终验证加载安装候选库。实际SocketCAN的ENOBUFS、真实总线拥塞、EINTR和短写没有由这些数据报测试覆盖。

## 生产接入清单（下表为接入前状态，P2物理门仍未关闭）

必须整体处理以下路径，不能只把一个 `write` 换成非阻塞，随后忽略返回值：

| 路径 | 当前行为 | 接入要求 |
| --- | --- | --- |
| read轮询 `refresh_all` | SDK逐电机发送，返回void、忽略失败 | 返回首个失败ID/errno，有限单次尝试；不能让read等待队列 |
| MIT手臂/夹爪发送 | collection发送返回void、忽略失败 | 使用可检查结果的有限批次，失效旧目标不能延后重放 |
| CSP/Speed位置或速度发送 | 硬件直接写入，部分忽略bool | 各帧检查失败；Speed共享I/O但不因此支持扭矩保护 |
| 故障暂停健康轴保持 | 直接发送，部分忽略失败 | 失败不能宣称“健康轴保持已送达”；不能自动重新使能 |
| read线程参数事务 | SAVE/WRITE/READ及写后复核调用SDK发送 | 参数失败返回具体信息，不阻塞控制线程、不自动重复写Flash |
| CSP/MIT激活 | 已校验部分发送结果、100 ms握手 | 配套单次发送，失败沿用启动清理；清理时长单独说明 |

发送失败必须进入明确、锁存且可诊断的传输故障处理，保留首因和电机/阶段/errno；不能把它当低负载READY、不能因队列短暂恢复就重放旧命令或自动解除。使用现有协调/运动入口关闭与任务终态机制，并验证两臂传播和夹爪状态。总线不接受帧时无法保证保持或制动送达，UI必须如实显示这一限制；单纯不阻塞不等于安全停止。

接入后需以真实生产硬件方法测试模拟成功/中途失败/队列满/恢复，不只测试SDK；检查保护LOCKED、控制器清理、报警和恢复后新目标语义，之后运行CSP/MIT FPC/JTC fake矩阵。P6真机仍需现场条件及范围确认，左J7根因/停稳条件未解决前不继续相关运动验收。生产 `torque_guard_enable=false`、90%/85%及已设恢复条件不变。

[本轮完整证据](../../docs/torque_guard_evidence/transmit_audit_20261116/summary.json)。


## 生产周期接入：`install_guard_cycle_tx`

运行期read轮询、MIT手臂、CSP/Speed参考、J8、故障停止/保持以及read线程参数事务均已改用单次try发送并检查返回值。MIT/轮询/新增夹爪路径使用现有电机/设备直接查找，未为本次发送改造增加周期指针数组；不据此声称整个驱动零分配或硬实时。其他旧路径与同步服务仍有限制，见下文。

任意发送失败保留首个臂、关节、系统errno和阶段：STATE_POLL、ARM_COMMAND、GRIPPER_COMMAND、FAULT_HOLD或PARAMETER。进入原同进程双臂故障暂停；有扭矩保护时在当前控制线程立刻将state/event接口更新为LOCKED，使用既有MotorFault暂停类别，准确的传输原因由safety_alert说明。保护关闭仍由硬件暂停覆盖并请求停用相关控制器；不靠return ERROR杀掉整个控制栈，不增加enable/disable/复位帧。首个电机故障与后来的首个TX错误分别锁存，左右臂都能看到；errno不伪装成电机固件故障位。

批次部分成功无法撤回：首个失败后停止发送后续正常参考，同一write开始尝试从最近已观测实测位置生成的受限停止/保持。之后只重算、尝试新的停止/保持参考，允许健康轴保持尝试；发送失败不被当作电机芯片故障而永久禁写该轴。总线恢复后仍锁存暂停，既有上游目标不能恢复或重放，也不自动使能。其他硬件首因锁存、故障轴禁写、RNEA预算和夹爪锚定逻辑保持。

这只能消除**用户态等待队列空间与忽略发送失败**的识别路径。已经被内核接受的旧命令可能仍在队列，无法通过这些API撤回，也可能先于后续保持帧到达；没有增加本地失败帧重发队列，不等于操作系统/设备没有旧帧。内核/调度、CAN锁、原分配或其他同步调用仍可耗时；单次send不等待队列空间不是4 ms完整周期保证。总线不能接受帧时，控制器无法保证停止/制动/姿态保持送达，应处理传输故障并按现场硬件处置，不能依靠软件保持承诺。

参数WRITE/SAVE失败立即结束事务并回复含传输首因的错误；写成功但下一周期读回query失败也结束，不自动重复写值或写Flash。暂时拥塞解除后不重放失败事务。SAVE成功仍只代表帧被本地接受，永久保存必须断电读回复核。用户明确发起的新参数请求仍按既有接口处理，不改变原参数操作授权/门禁语义。

非实时线程打印一次CAN TRANSMISSION FAILED，发布MOTION_PAUSED、errno/阶段、delivery=UNCONFIRMED。扭矩RViz面板固定报警区显示“CAN发送失败”“保持/制动送达未确认”，并保留先前实际电机故障，不将errno解码成过流/芯片故障。状态断流的原有保留/未知显示规则继续有效。已打开的RViz需重新启动才能加载新库。

### 此轮验证

- 硬件45项gtest（10个CTest入口），包含新增8项真实生产write/轮询/参数方法测试；使用阻塞AF_UNIX数据报和实际SDK try发送，队列填满产生真实EAGAIN，不访问PF_CAN。验证两臂、CSP/MIT、部分批次/夹爪失败、关闭保护、Speed共享传输、参数失败/写后query失败、无延期Flash/写值重放及真实ROS报警发布。
- 核心13项gtest、SDK6个CTest入口、面板11项gtest通过；新增首因测试覆盖ENOBUFS/EINTR编码锁存，未伪称在真实CAN注入这些错误。传输测试覆盖经典CAN；本轮没有生产硬件FD激活/发送故障验证。SDK上一阶段的FD本地数据报测试另计。
- 完整fake矩阵14项覆盖CSP/MIT FPC/JTC及三种MIT输入；运行时核对4库来自同一候选且模型为两个TorqueGuardTestSystem。该后端不执行真实CAN发送，不是传输故障端到端/真机拥塞验收。

本轮构建仅使用独立 `build_guard_cycle_tx/install_guard_cycle_tx`，SDK/core/hardware/panel配套；首次发现merged include中的旧SDK头遮蔽而失败，随后配套重建。测试fixture误用array.assign的失败及中间版本日志保留，最终结果单列；不将失败日志改写为通过。生产默认false和90%/85%不变，未使用真机、调J7增益或写Flash。

### 剩余旧路径与真实门

CSP/MIT激活/配置、Speed独立使能、失败失能清理、return_to_zero、独立诊断/看门狗同步服务还存在旧SDK发送或同步等待。本轮只改运行期控制路径，不声称全生命周期或所有参数服务均为无等待。真实SocketCAN拥塞/ENOBUFS、完整周期分位和deadline、停止距离、J7原因/安全停止、真实减载恢复、人工UI及历史FastDDS根因仍未闭环，P6/P7和goal未完成。

[最终源码/库哈希、XML、运行模型/库、矩阵及原失败日志](../../docs/torque_guard_evidence/transmit_cycle_20261116/summary.json)。
