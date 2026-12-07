//! JAKA 驱动实体 [`JakaRobot`]：把 JAKA 的 TCP/JSON 指令翻译成 `robot_behavior` 的统一接口。
//!
//! # 单位口径
//! 本文件对外（`robot_behavior` 侧）关节角一律**弧度**、位姿平移一律**米**、姿态**弧度**；
//! 只有发给控制器的报文里才是角度/毫米（见 `rad_to_deg` 与 `pose_to_jaka_cart`），
//! 从状态推送里读回来的值也要先换算（`to_radians`、`/1000.0`）。
//!
//! # 状态来源
//! 优先读状态推送缓存（控制器在 **TCP 10000** 上推送，新鲜度见 `UDP_STALE`），
//! 缓存不新鲜或不可用时才降级为 TCP 查询（`get_data` / `get_joint_pos`）。
//!
//! # 伺服会话
//! `servo_move(relFlag:1)` → 逐帧 `servo_j` → `servo_move(relFlag:0)` 的三段式由
//! `servo_session` 统一收尾；回执按"帧首 poll、本帧只发、退出 drain"处理。
//! 循环内不做任何 TCP 查询、不打印，否则 8ms 节拍失步会让控制器静默退出伺服。
//!
//! 错误统一走 `RobotResult` / `RobotException`，库内不使用 anyhow。

use crate::{JAKA_FREQUENCY, JAKA_VERSION, network::NetWork, robot_impl::RobotImpl, types::*};

use robot_behavior::{
    Arm, ArmState, CartesianPoseControl, ControlObservation, ControlObserver, ControlStep,
    ControlWith, Coord, EndPoint, FlangeSpace, JointPositionControl, JointSpace, JointState,
    Joints, LoadState, MoveTo, MoveTraj, OverrideOnce, Pose, Robot, RobotException, RobotResult,
    utils::rad_to_deg,
};
use rsruckig::{
    error::ThrowErrorHandler,
    prelude::{InputParameter, OutputParameter},
    result::RuckigResult,
    ruckig::Ruckig,
    util::DataArrayOrVec,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::VecDeque,
    marker::PhantomData,
    ops::ControlFlow,
    sync::{
        Arc, Mutex, RwLock,
        atomic::{AtomicBool, Ordering},
    },
    thread::sleep,
    time::{Duration, Instant},
};

type JakaControlObservers = Arc<Mutex<Vec<ControlObserver<RobotState>>>>;

/// `servo_j` 回执观测：ACK 到达延迟 + 控制器回的 `que_num`。
///
/// 只在伺服循环里累加，会话结束后一次性打印（`report_servo_ack`），
/// 因此不占用 8ms 控制回路的时间。
/// 由此可以看出控制器回执是否积压（收尾排空常缺 1 帧），
/// 以及协议 §8.3 的伺服队列深度是否在累积。
#[derive(Default)]
struct ServoAckStats {
    /// 每条 ACK 的到达延迟（微秒）：从本帧写入到被帧首 poll 取到。
    lat_us: Vec<f64>,
    /// 每条 ACK 里的 `que_num`（正常回执才有）。
    que: Vec<i64>,
    /// poll 到了回执、但本地没有对应发送时刻记录的次数（理论上应为 0）。
    missing_sent_at: usize,
    /// 被容忍的"控制器粘包解析异常"次数（可恢复丢帧）。
    recoverable: usize,
    /// 连续次数：收到一条正常 ACK 就清零。
    consecutive: usize,
    /// 最近一次可恢复异常发生在第几帧。
    last_recoverable_frame: Option<u64>,
}

/// 单次伺服会话最多容忍多少次"控制器粘包"异常。
///
/// 依据：控制器 `sdk.log` 2026-11-11 18:32:44 的 `ValueError: Extra data`。
/// 这种拒绝是控制器**解析层**抛的，只影响被粘住的那条命令，伺服模式本身没坏；
/// 而轨迹每帧只走 0.0056 rad，丢 1~2 点（0.3~0.6°）远小于原本 3~4° 的跟踪误差，
/// 由时间轴调度 + 限幅追赶自然补回。超过阈值仍按真故障终止。
const MAX_RECOVERABLE_SERVO_REJECTS: usize = 10;
const MAX_CONSECUTIVE_SERVO_REJECTS: usize = 3;

/// 判断一条 `servo_j` 拒绝是不是"可恢复的控制器粘包"。
///
/// 控制器对"一次 recv 收到两条 `servo_j`"会回 `{"errorCode":"1",
/// "errorMsg":"Exception: function call failed"}`（65B、不带 `cmdName`）。
/// 其它错误码（`-8` 不在伺服模式、`-63` 伺服未运行、`-31` 报文解析失败等）
/// 说明伺服状态已经不可信，必须立即终止。
fn is_recoverable_servo_reject(code: &str, msg: &str) -> bool {
    code.trim() == "1" && msg.contains("function call failed")
}

/// 分位数（`p` 取 0~1，入参必须是已排序切片；空切片返回 0）。
fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

/// 打印一次伺服会话的 ACK 观测（唯一打印点，不在 8ms 通路上）。
///
/// 注意延迟是**上界**：帧首 poll 的预算最多 2ms，回执早到就会被立即取走，
/// 晚到则要等下一帧——所以"延迟"里包含了轮询等待，不是纯网络往返。
fn report_servo_ack(st: &ServoAckStats) {
    let mut lat = st.lat_us.clone();
    lat.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut que: Vec<i64> = st.que.clone();
    que.sort_unstable();
    let que_nonzero = st.que.iter().filter(|q| **q != 0).count();
    let que_as_f64: Vec<f64> = que.iter().map(|q| *q as f64).collect();
    println!(
        "[servo] ACK 观测：{} 条（que_num 中位 {:.0} / p95 {:.0} / 最大 {:.0}，非 0 共 {} 条）；\
         到达延迟 中位 {:.2}ms / p95 {:.2}ms / 最大 {:.2}ms（含每帧最多 2ms 的 poll 预算，是上界）{}",
        st.lat_us.len(),
        percentile(&que_as_f64, 0.5),
        percentile(&que_as_f64, 0.95),
        percentile(&que_as_f64, 1.0),
        que_nonzero,
        percentile(&lat, 0.5) / 1000.0,
        percentile(&lat, 0.95) / 1000.0,
        percentile(&lat, 1.0) / 1000.0,
        if st.missing_sent_at > 0 {
            format!("；有 {} 条 ACK 找不到对应发送时刻", st.missing_sent_at)
        } else {
            String::new()
        }
    );
    // 可恢复的控制器粘包：单独一行，方便现场一眼确认"这轮是不是又粘包了"
    if st.recoverable > 0 {
        eprintln!(
            "[servo] 本轮已容忍 {} 次控制器解析异常（粘包，最近一次在第 {:?} 帧）：\
             被粘住的 servo_j 目标由控制器丢弃，轨迹大约丢 {}~{} 个点（约 {:.2}~{} 度），\
             已由时间轴调度 + 限幅追赶补回",
            st.recoverable,
            st.last_recoverable_frame,
            st.recoverable,
            st.recoverable * 2,
            st.recoverable as f64 * 0.32,
            format!("{:.2}", st.recoverable as f64 * 0.64)
        );
    }
}

// 计时器分辨率：Windows 上把系统计时器粒度提到 1ms。
// 只在伺服会话期间开启（见 `TimerResolutionGuard`），会话结束立刻恢复。
#[cfg(windows)]
#[link(name = "winmm")]
unsafe extern "system" {
    fn timeBeginPeriod(u_period: u32) -> u32;
    fn timeEndPeriod(u_period: u32) -> u32;
}

/// 伺服会话期间提升计时器分辨率，作用域结束自动恢复。
///
/// 为什么需要：Windows 默认 15.63ms 粒度下 `sleep(8ms)` 实际睡 ~15.4ms，
/// 伺服周期翻倍会让控制器"走完等下一帧"，表现为关节抖动。
///
/// 影响面：Win10 2004+ 起 `timeBeginPeriod` 是**按进程**生效，其他程序的 `sleep`
/// 精度不受影响；但系统计时器中断仍会提到 1000Hz，功耗/温度略升 —— 所以只在
/// 伺服会话的几秒内开启，而不是整个进程生命周期。
struct TimerResolutionGuard;

impl TimerResolutionGuard {
    fn new() -> Self {
        #[cfg(windows)]
        unsafe {
            timeBeginPeriod(1);
        }
        Self
    }
}

impl Drop for TimerResolutionGuard {
    fn drop(&mut self) {
        #[cfg(windows)]
        unsafe {
            timeEndPeriod(1);
        }
    }
}

// 线程优先级：伺服帧是"每 8ms 必须醒来"的硬实时任务。
// 默认优先级下会被记录线程 / 推送线程 / 系统杂项抢占，实测偶发 12~23ms 的唤醒延迟
// （`servo_diag` 里 dt_ms 的尖峰），每一次都让目标点晚到一帧、控制器停顿一下，
// 实机上就是一次顿挫。只在伺服会话期间提到 HIGHEST，会话结束恢复原值。
#[cfg(windows)]
#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetCurrentThread() -> isize;
    fn SetThreadPriority(h_thread: isize, n_priority: i32) -> i32;
    fn GetThreadPriority(h_thread: isize) -> i32;
}

/// `THREAD_PRIORITY_HIGHEST`（不是 `TIME_CRITICAL`：那个会把记录/推送线程饿死）
#[cfg(windows)]
const THREAD_PRIORITY_HIGHEST: i32 = 2;

/// 伺服会话期间提升当前线程优先级，作用域结束恢复。
struct ThreadPriorityGuard {
    #[cfg(windows)]
    prev: Option<i32>,
}

impl ThreadPriorityGuard {
    fn new() -> Self {
        #[cfg(windows)]
        unsafe {
            let handle = GetCurrentThread();
            let prev = GetThreadPriority(handle);
            SetThreadPriority(handle, THREAD_PRIORITY_HIGHEST);
            // `GetThreadPriority` 失败返回 -1（THREAD_PRIORITY_ERROR_RETURN），此时不恢复
            Self {
                prev: (prev != -1).then_some(prev),
            }
        }
        #[cfg(not(windows))]
        {
            Self {}
        }
    }
}

impl Drop for ThreadPriorityGuard {
    #[cfg(windows)]
    fn drop(&mut self) {
        unsafe {
            if let Some(prev) = self.prev {
                SetThreadPriority(GetCurrentThread(), prev);
            }
        }
    }
}

fn control_observers() -> JakaControlObservers {
    Arc::new(Mutex::new(Vec::new()))
}

/// 通知控制观察者：不持锁调用回调、不克隆 `RobotState`。
///
/// 两条理由：
/// 1. 每周期（125Hz）把 `RobotState`（含两个 String）整体克隆一次，就是一周期两次堆分配；
/// 2. 持锁调用用户回调，回调里一旦再调用 `before()/after()` 就自死锁。
///
/// 所以用 `try_lock` 拿不到锁就跳过本帧（观察者本来就不该拖慢控制环），
/// 是否需要通知由调用方先用 `observers_is_empty` 判断，没人注册时连克隆都不做。
fn notify_control_observers(
    observers: &JakaControlObservers,
    state: &RobotState,
    duration: Duration,
) {
    // `try_lock` 失败说明有人正在改观察者列表，直接跳过这一帧
    let Ok(mut observers) = observers.try_lock() else {
        return;
    };
    for observer in observers.iter_mut() {
        observer(state, duration);
    }
}

/// 观察者是否为空：为空时调用方不必克隆 `RobotState`。
fn observers_is_empty(observers: &JakaControlObservers) -> bool {
    observers
        .try_lock()
        .map(|list| list.is_empty())
        .unwrap_or(true)
}

/// 伺服透传的可调参数。
///
/// 全部由 `my_arm_app::config::ExecutionConfig` 注入（见 [`JakaRobot::set_servo_config`]），
/// 现场调参不必改库代码。
#[derive(Debug, Clone)]
pub struct ServoConfig {
    /// 单帧目标与实际位置的允许偏差（rad），超过就等待。
    pub tracking_window: f64,
    /// 等待跟踪误差收敛的最长时间（ms）。
    pub tracking_timeout_ms: u64,
    /// 排空判据：终点与实际位置的允许偏差（rad）。
    pub drain_tolerance: f64,
    /// 排空最长等待（s）。
    pub drain_timeout_secs: u64,
    /// 进入伺服模式后的稳定延时（ms）。
    pub enter_delay_ms: u64,
    /// 单帧步长预算系数：budget = ratio × 关节速度上限 × 1/125。
    pub step_budget_ratio: f64,
}

impl Default for ServoConfig {
    fn default() -> Self {
        Self {
            tracking_window: 0.15,
            tracking_timeout_ms: 200,
            drain_tolerance: 0.01,
            drain_timeout_secs: 5,
            enter_delay_ms: 50,
            step_budget_ratio: 0.8,
        }
    }
}

/// 状态推送的新鲜度上限。
///
/// 控制器在 **TCP 10000** 上推送状态帧；超过 50ms 没收到就认为断流。
/// 控制器侧配置为 8ms（`port10000_delay_ms=8`，可设的最小值），实测推送间隔
/// **p50 19.4ms / p95 40.3ms / max 51.9ms**——控制器达不到 8ms。
/// 50ms 与 max 相当接近，会偶发判 stale 并走降级分支；
/// 方案 3 恰好依赖这个"偶发降级"来限速，改成 150ms 反而会背压超时。
/// 常量名沿用历史的 `UDP_STALE`，避免波及多处引用；它现在指的是"状态推送"而不是 UDP。
const UDP_STALE: Duration = Duration::from_millis(50);

/// 从状态缓存（TCP 10000 推送）读取"新鲜且有效"的关节角（弧度）。
///
/// 统一在这里做校验，避免各处调用点各写一份判据：
/// - 必须有 `recv_at` 且不超过 `UDP_STALE`；
/// - 全 0 仍视为无效（经验保护，作为额外兜底，避免把未初始化的零位当真）；
/// - `N` 超过状态里实际关节数时返回 None 而不是 panic。
///
/// 注意 `joint_actual_position` 是 `[f64; 9]`，而推送只给 6 维、其余补 0
/// （见 `types/robot_state.rs::fill_f64_array`），所以这里取前 `N.min(6)` 个：
/// 不夹的话 `N > 6` 会把补位的 0 当成关节角返回。
fn fresh_joint_rad<const N: usize>(state: &RwLock<RobotState>) -> Option<[f64; N]> {
    let guard = state.read().unwrap_or_else(|poisoned| poisoned.into_inner());
    if !guard.is_fresh(UDP_STALE) {
        return None;
    }
    let q: [f64; N] = guard.joint_actual_position.get(..N.min(6))?.try_into().ok()?;
    if q.iter().all(|v| *v == 0.0) {
        return None;
    }
    Some(q.map(f64::to_radians))
}

/// 无状态推送时的兜底：用 TCP `get_joint_pos` 读一次实际关节角（弧度）。
///
/// 官方虚拟实机没有状态推送，所有"依赖推送状态"的前置校验/闭环等待都会失效。
/// 这里给出一条 TCP 兜底路径，最多重试 3 次；`robot_behavior` 的错误统一转成 `None`，
/// 由调用方决定是"报错拒绝"还是"继续等待"。
fn tcp_joint_rad<const N: usize>(
    robot: &mut crate::robot_impl::RobotImpl<N>,
) -> Option<[f64; N]>
where
    [f64; N]: serde::Serialize + for<'a> serde::Deserialize<'a>,
{
    for attempt in 0..3 {
        match robot._get_joint_pos() {
            Ok(state) => {
                return <[f64; N]>::try_from(&state.joint_pos[..N.min(state.joint_pos.len())])
                    .ok()
                    .map(|q| q.map(f64::to_radians));
            }
            Err(err) => {
                eprintln!("[TCP 兜底] 第 {} 次 get_joint_pos 失败: {:?}", attempt + 1, err);
                sleep(Duration::from_millis(20));
            }
        }
    }
    None
}

/// 伺服循环的节拍统计。
///
/// 循环内只累加、循环结束一次性打印：`println!` 是同步写 stdout，
/// 在 125Hz 控制回路里本身就是抖动源，任何打印都不能落在下发循环里。
#[derive(Debug, Default)]
struct ServoLoopStats {
    frames: u64,
    slow_frames: u64,
    first_slow_frame: Option<u64>,
    worst_gap_ms: f64,
    worst_cost_ms: f64,
}

impl ServoLoopStats {
    /// 每帧调用一次（只做加法，不做 IO）。
    fn observe(&mut self, frame: u64, gap_ms: f64, cost_ms: f64, period_ms: f64) {
        self.frames += 1;
        if gap_ms > period_ms * 1.5 || cost_ms > period_ms * 2.0 {
            self.slow_frames += 1;
            if self.first_slow_frame.is_none() {
                self.first_slow_frame = Some(frame);
            }
            self.worst_gap_ms = self.worst_gap_ms.max(gap_ms);
            self.worst_cost_ms = self.worst_cost_ms.max(cost_ms);
        }
    }

    /// 伺服会话结束后一次性打印（这是唯一的输出点）。
    fn report(&self, period: Duration) {
        if self.frames == 0 {
            return;
        }
        let period_ms = period.as_secs_f64() * 1000.0;
        if self.slow_frames == 0 {
            println!(
                "[servo] 伺服循环结束：{} 帧，无超时帧（目标 {:.2}ms/帧）",
                self.frames, period_ms
            );
            return;
        }
        println!(
            "[servo] 伺服循环结束：{} 帧，其中 {} 帧超时（首帧号 {}，最大帧间隔 {:.2}ms，\
             最大单帧耗时 {:.2}ms，目标 {:.2}ms/帧）",
            self.frames,
            self.slow_frames,
            self.first_slow_frame.unwrap_or(0),
            self.worst_gap_ms,
            self.worst_cost_ms,
            period_ms
        );
    }
}

/// 读取共享状态里的控制器报警 / 保护性停止 / 急停，返回统一的异常；都没有则 `None`。
///
/// 只读状态缓存，零 TCP 成本，可以在 8ms 伺服循环里每帧调用；
/// 状态推送不可用时缓存不会更新，这里恒为 `None`（已知代价）。
fn state_alarm(state: &RwLock<RobotState>) -> Option<RobotException> {
    let guard = state.read().unwrap_or_else(|poisoned| poisoned.into_inner());
    if !guard.error_code.is_empty() && guard.error_code != "0" {
        return Some(RobotException::CommandException(format!(
            "控制器报警: 0x{}, msg={}",
            guard.error_code, guard.error_msg
        )));
    }
    if guard.protective_stop[0] {
        return Some(RobotException::CommandException("保护性停止".to_string()));
    }
    if guard.emergency_stop[0] {
        return Some(RobotException::CommandException("急停被按下".to_string()));
    }
    None
}

/// JAKA 机器人驱动实体。
///
/// `T` 是具体机器人型号标记，`N` 是关节数量。该类型同时实现
/// [`Robot`]、[`Arm`]、[`MoveTo`]、[`MoveTraj`] 和 [`ControlWith`] 等
/// `robot_behavior` 行为特征，把 JAKA TCP/JSON 指令转换为统一的行为接口。
///
/// 外部调用应优先使用 `robot_behavior::behavior::*` 中的统一入口，例如
/// `move_to::<JointSpace<N>>()` 和 `control_with::<JointPositionControl<N>, _>()`。
pub struct JakaRobot<T, const N: usize> {
    pub(crate) marker: PhantomData<T>,
    pub robot_impl: RobotImpl<N>,
    pub(crate) robot_state: Arc<RwLock<RobotState>>,
    before_observers: JakaControlObservers,
    after_observers: JakaControlObservers,
    // 此处曾有一个 `streaming_handle`：一个启动后立刻结束的空线程，只占一个 JoinHandle，没有作用。
    pub(crate) is_moving: bool,
    /// 运动期间把实际关节角推给上层记录线程。
    ///
    /// 为什么需要：JAKA 虚拟实机只允许一条 TCP 连接（开第二条会把第一条踢掉），
    /// 而 `move_to` / `servo_stream` 期间主线程一直持有连接与锁，
    /// 记录线程既不能另开连接、也抢不到锁 —— 实测记录只剩 2~5 个点。
    /// 所以由主线程在"本来就要读状态"的地方顺手 push，记录线程只负责取。
    ///
    /// 每项是 `(Instant, q)`，`q` 为弧度：记录线程按**样本时刻**写盘，
    /// 而不是按"取到样本的时刻"，否则一次 drain 多个样本会挤在同一个时间戳上。
    pub(crate) sample_sink: Option<Arc<Mutex<Vec<(Instant, [f64; N])>>>>,
    /// `wait_complete` 是否已被证实不可用（虚拟实机返回 errorCode 1）。
    /// 第一次失败后置 true，后面直接走轮询 `get_data().inpos`，避免每条运动都多一次失败往返。
    pub(crate) wait_complete_unsupported: bool,
    /// 伺服透传参数（由上层注入）。
    pub(crate) servo: ServoConfig,
    pub(crate) coord: OverrideOnce<Coord>,
    pub(crate) max_vel: OverrideOnce<[f64; N]>,
    pub(crate) max_acc: OverrideOnce<[f64; N]>,
    pub(crate) max_cartesian_vel: OverrideOnce<f64>,
    pub(crate) max_cartesian_acc: OverrideOnce<f64>,
    pub(crate) max_rotation_vel: OverrideOnce<f64>,
    pub(crate) max_rotation_acc: OverrideOnce<f64>,
}

impl<T, const N: usize> JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    /// 下发一条阻塞式运动并等到真正到位；成功失败都会复位 `is_moving`。
    ///
    /// 不在失败路径上复位 `is_moving` 的话，它就会永远停在 `true`，
    /// 之后所有运动都会被 "Robot is moving" 拒绝，只能重启程序。
    ///
    /// 优先用 `wait_complete`（真机支持，零额外流量），一旦失败就**标记并回退**到
    /// 轮询 `get_data().inpos`（虚拟实机不支持这条命令）。标记只置一次，
    /// 后续运动不再浪费一次失败往返。
    fn run_blocking_move<F>(&mut self, command: F) -> RobotResult<()>
    where
        F: FnOnce(&mut RobotImpl<N>) -> RobotResult<DefaultState>,
    {
        self.is_moving = true;
        let result = (|| {
            command(&mut self.robot_impl)?;
            if self.wait_complete_unsupported {
                self.wait_motion_done()?;
            } else {
                match self.robot_impl._wait_complete() {
                    Ok(_) => {
                        // `wait_complete` 在真机上只回执"指令已接收"：实测它返回后仍是
                        // inpos=false、curr_tcp_trans_vel≈140mm/s（还在运动）。
                        // 所以统一交给 `wait_motion_done`：判据是 `inpos && |v|<1` 连续 2 次，
                        // 超时 `drain_timeout_secs.max(3) × 3`（当前 15s），足够覆盖大位移单段；
                        // 1~5s 的短超时反而会在正常运动途中误报"未到位"。
                        self.wait_motion_done()?;
                    }
                    Err(err) => {
                        eprintln!(
                            "[wait_complete] 控制器不支持该命令（{:?}），后续改为轮询 get_data().inpos",
                            err
                        );
                        self.wait_complete_unsupported = true;
                        self.wait_motion_done()?;
                    }
                }
            }
            Ok(())
        })();
        self.is_moving = false;   // 无论成功失败都复位
        result
    }

    /// 等当前运动真正结束（轮询 `get_data().inpos`，判据 `inpos && |v|<1` 连续 2 次）。
    ///
    /// - 需要"连续 2 次 inpos=true"才算到位：刚下发指令时控制器可能还没开始动，
    ///   第一拍读到的 inpos 仍是上一段运动留下的 true；
    /// - 超时取伺服排空超时的 3 倍（`max(3)` 后再乘 3，即至少 9s、默认 15s）：
    ///   大位移/低倍率下单段可能很久，但仍要在断链时快速失败。
    ///   读超时（socket 2s）与这里无关，出错会立即返回。
    fn wait_motion_done(&mut self) -> RobotResult<()> {
        let timeout = Duration::from_secs(self.servo.drain_timeout_secs.max(3) * 3);
        let start = Instant::now();
        let mut consecutive = 0usize;
        let mut polls = 0usize;
        // 先给控制器一点时间把指令排上（否则会读到上一段的 inpos=true）
        sleep(Duration::from_millis(20));
        loop {
            let data = self.robot_impl._get_data()?;
            polls += 1;
            // 顺手把实际关节角推给记录线程（本来就要读这一帧）
            if let Ok(q) = <[f64; N]>::try_from(&data.joint_actual_position[..N.min(6)]) {
                self.push_sample(q.map(f64::to_radians));
            }
            if data.inpos && data.curr_tcp_trans_vel.abs() < 1.0 {
                consecutive += 1;
                if consecutive >= 2 {
                    return Ok(());
                }
            } else {
                consecutive = 0;
            }
            if start.elapsed() > timeout {
                return Err(RobotException::CommandException(format!(
                    "等待运动到位超时（{}s，轮询 {} 次，inpos 仍为 false）",
                    timeout.as_secs(),
                    polls
                )));
            }
            sleep(Duration::from_millis(10));
        }
    }

    /// 注入伺服透传参数（覆盖默认的 [`ServoConfig`]）。
    pub fn set_servo_config(&mut self, servo: ServoConfig) {
        self.servo = servo;
    }

    /// 注册采样接收器（`None` 表示关闭）。
    ///
    /// 接收器里带 `Instant`，记录线程按样本时刻写盘。
    pub fn set_sample_sink(&mut self, sink: Option<Arc<Mutex<Vec<(Instant, [f64; N])>>>>) {
        self.sample_sink = sink;
    }

    /// 把一次实际关节角（弧度，含采样时刻）推给接收器；队列超过 20 万点时丢弃最旧的一半。
    pub(crate) fn push_sample(&self, q: [f64; N]) {
        if let Some(sink) = &self.sample_sink {
            if let Ok(mut guard) = sink.lock() {
                // 防御：上层异常退出时不要无限涨内存（保留最近 200k 点）
                if guard.len() >= 200_000 {
                    guard.drain(..100_000);
                }
                guard.push((Instant::now(), q));
            }
        }
    }

    /// 状态推送是否新鲜（TCP 10000，`JakaA5::new` 会起一个读线程）。
    ///
    /// 推送线程收到状态帧时会写 `recv_at`；从没收到过推送时恒为 `false`。
    /// 函数名沿用 `udp_is_fresh`，避免波及上层调用点。
    /// 上层在启动时探测一次，据此决定：禁用方案 5、静态检查改走 TCP、看门狗频率。
    pub fn udp_is_fresh(&self, max_ms: u64) -> bool {
        let guard = self
            .robot_state
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        guard.is_fresh(Duration::from_millis(max_ms))
    }

    /// 读取当前伺服参数（便于上层打印/自检）。
    pub fn servo_config(&self) -> &ServoConfig {
        &self.servo
    }

    pub fn set_tio_vout(&mut self, tio: TioVout) -> RobotResult<()> {
        let data = match tio {
            TioVout::Enable(mode) => match mode {
                TioVoutMode::V12V => SetTioVoutParamData { tio_vout_ena: 1, tio_vout_vol: 0 },
                TioVoutMode::V24V => SetTioVoutParamData { tio_vout_ena: 1, tio_vout_vol: 1 },
            },
            TioVout::Disable => SetTioVoutParamData { tio_vout_ena: 0, tio_vout_vol: 0 },
        };
        self.robot_impl._set_tio_vout_param(data)?.into()
    }

    pub fn get_tio_vout(&mut self) -> RobotResult<TioVout> {
        let state = self.robot_impl._get_tio_vout_param()?;
        let tio = match state.tio_vout_ena {
            0 => TioVout::Disable,
            1 => match state.tio_vout_vol {
                0 => TioVout::Enable(TioVoutMode::V12V),
                1 => TioVout::Enable(TioVoutMode::V24V),
                _ => {
                    return Err(RobotException::CommandException(
                        "Invalid TIO VOUT voltage".to_string(),
                    ));
                }
            },
            _ => {
                return Err(RobotException::CommandException(
                    "Invalid TIO VOUT enable status".to_string(),
                ));
            }
        };
        Ok(tio)
    }

    /// 带过渡半径的笛卡尔直线运动（非阻塞连续下发）。
    ///
    /// `target` 的平移单位米、姿态弧度；`tol` 是过渡半径（单位 **mm**）。
    /// `tol > 0` 时机器人会在距离目标点 `tol` 处开始平滑过渡，`tol == 0` 时精准到达。
    pub fn move_to_with_tol(&mut self, target: robot_behavior::Pose, tol: f64) -> RobotResult<()> {
        let move_data = crate::types::MoveLData {
            cart_position: crate::robot::pose_to_jaka_cart(target),
            speed: self.max_cartesian_vel.get() * 1000.0,
            accel: self.max_cartesian_acc.get() * 1000.0,
            relflag: 0,
            tol,
            is_block: false, // 方案4/5 核心：必须非阻塞，才能塞满控制器队列
        };

        // 非阻塞下发：不置 `is_moving`。调用方（方案 4）要靠外部轮询判断是否结束，
        // 而 `is_moving` 只表示"阻塞式运动进行中"。
        let applied: RobotResult<()> = self.robot_impl._move_l(move_data)?.into();
        applied
    }

    /// 非阻塞的关节运动下发（专用于连续轨迹）；`target` 为弧度。
    pub fn move_joint_non_blocking(&mut self, target: [f64; N]) -> RobotResult<()> {
        // 按各轴上限里最小的那个下发：JAKA A5 各轴限值不同（J4~J6 更快），
        // 取最小值更安全，也与 `MoveTo` 的语义一致。
        let speed = self
            .max_vel
            .get()
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min)
            .to_degrees();
        let accel = self
            .max_acc
            .get()
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min)
            .to_degrees();
        let move_data = JointMoveData::<N> {
            joint_position: rad_to_deg(target),
            speed,
            accel,
            relflag: 0,
        };
        self.robot_impl._joint_move(move_data)?;
        Ok(())
    }

    /// 纯伺服透传：逐帧下发 `servo_j`，带背压控流、起点与步长校验、错误检查、排空等待。
    ///
    /// `traj` 为关节角轨迹（弧度），相邻点间隔预期 `1/JAKA_FREQUENCY`（8ms）。
    /// 逐帧循环内**完全开环**：不读 TCP 状态、不打印（见循环内说明）。
    ///
    /// 失败语义：轨迹为空、起点与当前实际位置偏差超过 `tracking_window`、
    /// 某帧步长超出预算、进入伺服失败、`servo_j` 被控制器拒绝、或排空超时都返回 `Err`。
    /// 无论哪种失败，退出前都会尽力下发 `servo_move(relflag: 0)`（由 `servo_session` 收尾）。
    ///
    /// 错误类型统一走 `RobotResult` / `RobotException`（库内不使用 anyhow）。
    pub fn servo_stream(&mut self, traj: &[[f64; N]]) -> RobotResult<()> {
        if traj.is_empty() {
            return Err(RobotException::CommandException("传入的轨迹点为空！".to_string()));
        }

        // 状态推送没到时（刚启动 / 断线重连中），`fresh_joint_rad` 拿不到数据。
        // 这里用 TCP `get_joint_pos` 读一次实际关节角（最多 3 次）；
        // 起点偏差校验照旧，只是数据来源换成 TCP。
        let now = match fresh_joint_rad::<N>(&self.robot_state) {
            Some(q) => q,
            None => {
                eprintln!("[伺服透传] 没有新鲜的状态推送，改用 TCP get_joint_pos 读取起点");
                tcp_joint_rad::<N>(&mut self.robot_impl).ok_or_else(|| {
                    RobotException::CommandException(
                        "进入伺服前既拿不到状态推送、也读不到 TCP 关节角，拒绝执行".to_string(),
                    )
                })?
            }
        };
        let mut worst_start = 0.0_f64;
        for k in 0..N {
            worst_start = worst_start.max((traj[0][k] - now[k]).abs());
        }
        if worst_start > self.servo.tracking_window {
            return Err(RobotException::CommandException(format!(
                "轨迹起点与当前实际位置相差 {:.3} rad（阈值 {:.3}），请先运动到起点再执行伺服透传",
                worst_start, self.servo.tracking_window
            )));
        }

        // 逐帧步长预算检查：
        // 预算 = 系数 × 当前关节速度上限（已含 global_scale）× 1/125。
        // 这样 dt=0.05（每帧 0.12rad）或 dt=0.0001（回放慢 80 倍）都会被立刻拦下，
        // 而不是等控制器报错。
        let period = Duration::from_secs_f64(1. / JAKA_FREQUENCY); // 指令下发周期（8ms）
        let dt = period.as_secs_f64();
        let bounds = self.max_vel.get();
        let mut worst_frame = 0usize;
        let mut worst_ratio = 0.0_f64;
        for (index, pair) in traj.windows(2).enumerate() {
            for k in 0..N {
                let step = (pair[1][k] - pair[0][k]).abs();
                let budget = self.servo.step_budget_ratio * bounds[k] * dt;
                if budget > 0.0 {
                    let ratio = step / budget;
                    if ratio > worst_ratio {
                        worst_ratio = ratio;
                        worst_frame = index + 1;
                    }
                }
            }
        }
        if worst_ratio > 1.0 {
            return Err(RobotException::CommandException(format!(
                "轨迹第 {} 帧步长是逐帧预算的 {:.2} 倍（dt 应等于 1/125≈0.008s，\
                 且规划端的限位应与执行端 global_scale 一致）",
                worst_frame, worst_ratio
            )));
        }

        let state = self.robot_state.clone();
        let servo = self.servo.clone();
        // 本入口不自己采样（见循环内说明），因此不需要从 sink 取数据。
        let last_target = *traj.last().unwrap();
        let traj = traj.to_vec();

        // 整个循环交给 `servo_session` 统一收尾：进入/退出伺服、复位 `is_moving` 都在那里，
        // 循环体里用 `?` 提前返回也不会漏掉 `servo_move(relflag: 0)`。
        self.servo_session(move |robot, _state_arc, period| {
            sleep(Duration::from_millis(servo.enter_delay_ms));

            // 逐帧下发
            let mut exec_err: Option<RobotException> = None;
            for target in traj.iter() {
                let tick_start = Instant::now();

                // 下发前背压：等待实际位置跟上，防止积压。
                if let Err(e) = wait_tracking_ready(&state, &servo, target) {
                    exec_err = Some(e);
                    break;
                }

                // 下发 servo_j（统一用 RobotException 拦截）
                let applied: RobotResult<()> = match robot
                    ._servo_j(ServoJData::<N> { joint_angles: rad_to_deg(*target), relflag: 0 })
                {
                    Ok(state) => state.into(),
                    Err(err) => Err(err),
                };
                if let Err(e) = applied {
                    exec_err = Some(e);
                    break;
                }
                // 动态补偿休眠（8ms）
                let elapsed = tick_start.elapsed();
                if elapsed < period {
                    sleep(period - elapsed);
                }
                // 逐帧循环内**不做任何 IO**：不读 TCP 状态、不打印。
                // 一次 `get_data`（6.8KB）要 8~10ms，落在这一帧上就必然迟到，直接破坏 8ms 节拍，
                // 所以与关节版"完全开环"保持一致：
                // - 采样：伺服期间的记录由上层读状态推送或起止各记一点；
                // - 报警：只保留循环外/循环头的 `state_alarm`（读状态缓存，零 TCP 成本）。
                // 本入口当前不被 `move_with_json` 调用（方案 5 走 `control_with_flow`），
                // 保留它是给想用 libjaka 内部纯循环的场合做备选，因此必须同样是开环的。
                // 打印同理：125Hz 下同步写 stdout 本身就是毫秒级抖动源，整段循环静默，
                // 退出后才一次性给出结果。
            }
            // 唯一的进度输出点（不在逐帧通路上）
            println!(
                "[伺服透传模式] 逐帧下发结束：计划 {} 个点，{}",
                traj.len(),
                if exec_err.is_some() { "中途出错" } else { "全部下发完成" }
            );
            // 排空等待（必须传入终点，否则不知道何时真正跑完）
            if exec_err.is_none() {
                if let Err(e) = wait_drain(robot, &state, &servo, &last_target) {
                    exec_err = Some(e);
                }
            }
            // 有执行错误就往上抛，不要吞掉
            if let Some(e) = exec_err {
                return Err(e);
            }
            Ok(())
        })
    }

    /// 伺服会话统一收尾：进入 → 执行 → 退出 → 合并错误。
    ///
    /// `servo_stream` 与两个 `control_with_flow` 共用这一处，进入/退出只有一份实现，
    /// 闭包里用 `?` 提前返回也不会漏掉退出伺服与 `is_moving` 复位。
    ///
    /// 状态机边界：
    /// - 进入前 `is_moving == true` 直接拒绝，伺服会话不允许嵌套；
    /// - `servo_move(relFlag:1)` 之后必须确认 `in_servomove`（`errorCode=0` 不等于控制器接受）；
    /// - 无论 `body` 成败都发 `servo_move(relFlag:0)`；
    /// - 两边都出错时合并为 [`RobotException::ControlSession`]，
    ///   同时保留 `primary` 与 `cleanup` 两条原因。
    fn servo_session<F>(&mut self, body: F) -> RobotResult<()>
    where
        F: FnOnce(&mut RobotImpl<N>, Arc<RwLock<RobotState>>, Duration) -> RobotResult<()>,
    {
        if self.is_moving {
            return Err(RobotException::CommandException(
                "Robot is moving".to_string(),
            ));
        }
        self.is_moving = true;

        // 计时器分辨率：
        // Windows 默认计时器粒度 15.63ms，`sleep(8ms)` 实际睡 ~15.4ms，伺服周期直接翻倍，
        // 控制器走完当前目标后要等下一帧 → 关节"走走停停"（抖动）。
        // 只在伺服会话期间把粒度提到 1ms，会话一结束立刻恢复（RAII，错误路径也覆盖），
        // 不在整个进程生命周期里常开，避免长期影响系统功耗。
        let _timer_res = TimerResolutionGuard::new();
        // 线程优先级同理：伺服会话期间提到 HIGHEST，减少被其他线程抢占造成的
        // 唤醒延迟（那是 dt 尖峰与顿挫的直接来源）。
        let _prio = ThreadPriorityGuard::new();

        let state = self.robot_state.clone();
        let period = Duration::from_secs_f64(1. / JAKA_FREQUENCY);

        // 进入伺服模式（不用 `?`，否则会跳过下面的收尾）
        let enter: RobotResult<()> = match self.robot_impl._servo_move(ServoMoveData { relflag: 1 }) {
            Ok(state) => state.into(),
            Err(err) => Err(err),
        };

        // `servo_move(relFlag:1)` 返回 `errorCode=0` **不等于**控制器接受了：
        // 实测存在"返回成功、机器人却不动"的静默失效（EDG 开启、控制器自己退出伺服等）。
        // 这里进入后立刻查一次 `is_in_servomove`（协议 §8.1，一条轻量往返，只在会话边界发生）。
        let enter = match enter {
            Ok(()) => match self.probe_in_servomove() {
                Ok(true) => Ok(()),
                Ok(false) => Err(RobotException::CommandException(
                    "servo_move(relFlag:1) 返回成功，但控制器 in_servomove=false（未真正进入伺服模式）"
                        .to_string(),
                )),
                // 探测本身失败（命令不可用 / 超时）**不阻断**：
                // 这只是安全增强，不能因为一次查询把本来能跑的伺服会话挡掉。
                Err(err) => {
                    eprintln!("[伺服] 警告：进入后查询 is_in_servomove 失败（{err:?}），继续执行");
                    Ok(())
                }
            },
            Err(err) => Err(err),
        };

        let result = match enter {
            Ok(()) => body(&mut self.robot_impl, state, period),
            Err(err) => Err(err),
        };

        // 无论闭包成功与否，强制退出伺服并复位状态（这里同样不用 `?`）
        let stop: RobotResult<()> = match self.robot_impl._servo_move(ServoMoveData { relflag: 0 }) {
            Ok(state) => state.into(),
            Err(err) => Err(err),
        };

        // 退出后再查一次：会话跑完仍报 `in_servomove=true`，
        // 说明控制器没接受退出（或者中途自己退出又没报错）。**只告警**，
        // 不覆盖 `stop`/`result` 的原始错误——否则真实原因会被这条探测掩盖。
        match self.probe_in_servomove() {
            Ok(false) => {}
            Ok(true) => eprintln!(
                "[伺服] 警告：servo_move(relFlag:0) 之后控制器仍报 in_servomove=true，请用示教器确认状态"
            ),
            Err(err) => eprintln!("[伺服] 警告：退出后查询 is_in_servomove 失败：{err:?}"),
        }

        self.is_moving = false;

        // 合并错误：如果闭包和退出都有错，合并为 ControlSession
        match (result, stop) {
            (Err(primary), Err(cleanup)) => Err(RobotException::ControlSession {
                primary: Box::new(primary),
                cleanup: Box::new(cleanup),
            }),
            (Err(e), _) => Err(e),
            (Ok(()), Err(e)) => Err(e),
            (Ok(()), Ok(())) => Ok(()),
        }
    }

    /// 查询 `in_servomove`，并把控制器错误码转成 `Err`。
    ///
    /// 与公开的 [`Self::is_in_servomove`] 的区别：这个供 `servo_session` 内部使用，
    /// 只做"状态查询 + 错误码翻译"，不做任何恢复动作。
    fn probe_in_servomove(&mut self) -> RobotResult<bool> {
        let state = self.robot_impl._is_in_servomove()?;
        if !state.error_code.is_empty() && state.error_code != "0" {
            return Err(RobotException::CommandException(format!(
                "is_in_servomove 被控制器拒绝: 0x{} ({})",
                state.error_code, state.error_msg
            )));
        }
        Ok(state.in_servomove)
    }

    /// 读取状态：优先用状态推送缓存（TCP 10000，不占用指令通道），缓存不新鲜时降级为 TCP 查询。
    ///
    /// 返回的关节角单位为弧度、位姿平移单位为米；降级路径只填关节角，位姿留空。
    pub fn state_udp(&mut self) -> RobotResult<ArmState<N>> {
        // `read()` 的守卫必须限制在这个块内：若让它活到函数结束，
        // 下面 TCP 降级查询的整个网络往返期间都会阻塞推送的写线程。
        let snapshot = {
            let state = self
                .robot_state
                .read()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            // 状态推送里带了错误码就在后台打印警告（`errcode` 已在解析时归一化为十进制）
            if !state.error_code.is_empty() && state.error_code != "0" {
                eprintln!(
                    "[状态推送报警] 错误码: {}，信息: {}",
                    state.error_code, state.error_msg
                );
            }
            if state.protective_stop[0] {
                eprintln!("[状态推送报警] 机械臂触发了保护性停止！");
            }

            // 统一的"新鲜度 + 有效性"判断
            let joint = state
                .joint_actual_position
                .get(..N)
                .and_then(|slice| <[f64; N]>::try_from(slice).ok())
                .filter(|q| !q.iter().all(|v| *v == 0.0))
                .filter(|_| state.is_fresh(UDP_STALE));

            joint.map(|joint| {
                // 下面的 `actual_position` 读取都在同一个块内完成，随后立即释放锁
                let cartesian_tran: [f64; 3] = state.actual_position[0..3]
                    .try_into()
                    .expect("actual_position 至少 6 维");
                let cartesian_rot: [f64; 3] = state.actual_position[3..6]
                    .try_into()
                    .expect("actual_position 至少 6 维");
                (joint, cartesian_tran, cartesian_rot)
            })
        };

        // 如果状态有效（非全0），直接转换并返回
        if let Some((joint, cartesian_tran, cartesian_rot)) = snapshot {
            let joint = joint.map(|f| f.to_radians()); // 状态推送里是角度，需要转弧度

            let cartesian_tran = cartesian_tran.map(|f| f / 1000.0); // mm 转 m
            let cartesian_rot = cartesian_rot.map(|f| f.to_radians());
            let pose_o_to_ee = robot_behavior::Pose::Euler(cartesian_tran, cartesian_rot);

            return Ok(ArmState {
                joint: robot_behavior::StateView::from_meas(robot_behavior::JointSample {
                    q: Some(joint), dq: None, ddq: None, tau: None, dtau: None,
                }),
                flange: robot_behavior::StateView::from_meas(robot_behavior::SpatialSample {
                    pose: Some(pose_o_to_ee), vel: None, acc: None, wrench: None,
                }),
                load: None,
                ..Default::default()
            });
        }

        // 状态推送没数据时，打印警告，退回走 TCP 查询
        eprintln!("[UDP 警告] UDP 状态数据为空或已过期，自动降级为 TCP 查询...");
        let joint_pos_state = self.robot_impl._get_joint_pos()?;
        let joint_rad: [f64; 6] = joint_pos_state.joint_pos.map(|f| f.to_radians());
        let joint_array: [f64; N] = joint_rad[..N]
            .try_into()
            .map_err(|_| RobotException::CommandException("控制器的关节数量与泛型 N 不匹配".to_string()))?;
        // 只构造包含关节角的 ArmState，位姿留空
        Ok(ArmState {
            joint: robot_behavior::StateView::from_meas(robot_behavior::JointSample {
                q: Some(joint_array), dq: None, ddq: None, tau: None, dtau: None,
            }),
            flange: robot_behavior::StateView::from_meas(robot_behavior::SpatialSample {
                pose: None, vel: None, acc: None, wrench: None,
            }),
            load: None,
            ..Default::default()
        })
    }

    /// 查询控制器是否处于 servo 模式（协议 §8.1）。
    ///
    /// 用途：`servo_move(relFlag:1)` 与 `servo_j` 都可能"返回成功、机器人却不动"。
    /// 进/退伺服各查一次，可一次性覆盖「EDG 开启后 `servo_j` 静默失效」
    /// 与「控制器自己静默退出伺服模式」两类静默故障。
    pub fn is_in_servomove(&mut self) -> RobotResult<bool> {
        let state = self.robot_impl._is_in_servomove()?;
        if !state.error_code.is_empty() && state.error_code != "0" {
            return Err(RobotException::CommandException(format!(
                "is_in_servomove 被控制器拒绝: 0x{} ({})",
                state.error_code, state.error_msg
            )));
        }
        Ok(state.in_servomove)
    }

    /// 查询当前工具坐标系编号（只读，一条 TCP 往返）。
    ///
    /// 程序内部 FK 一律是**法兰口径**；控制器若残留非 0 的工具坐标系，
    /// 就会出现"控制器说 TCP、程序说法兰"的双基准，必须在执行前拦一次。
    pub fn curr_tool_id(&mut self) -> RobotResult<u8> {
        let state = self.robot_impl._get_curr_tool_id()?;
        if !state.error_code.is_empty() && state.error_code != "0" {
            return Err(RobotException::CommandException(format!(
                "get_curr_tool_id 被控制器拒绝: 0x{} ({})",
                state.error_code, state.error_msg
            )));
        }
        Ok(state.id)
    }

    /// 暴露底层的共享状态缓存，供记录线程无锁读取。
    pub fn get_shared_state(&self) -> Arc<RwLock<RobotState>> {
        self.robot_state.clone()
    }

    /// 轻量级获取关节角（弧度），专用于 TCP 降级时的记录轮询。
    pub fn get_joint_pos_lightweight(&mut self) -> RobotResult<[f64; N]> {
        // 底层直接调 get_joint_pos 指令，只返回 6 个 float
        let state = self.robot_impl._get_joint_pos()?;
        // 转成弧度并返回；N 与实际关节数不符时返回错误而不是 panic
        let joint_rad: [f64; N] = state
            .joint_pos
            .get(..N)
            .and_then(|slice| <[f64; N]>::try_from(slice).ok())
            .ok_or_else(|| {
                RobotException::CommandException(format!(
                    "控制器的关节数量与泛型 N={} 不匹配",
                    N
                ))
            })?;
        Ok(joint_rad.map(|f| f.to_radians()))
    }
}

/// 跟踪误差背压：报警/保护/跟踪误差过大时等待收敛（自由函数，供 `servo_session` 内部闭包调用）。
///
/// 拿不到新鲜关节状态时直接放行，由调用方的 8ms 步进负责限速；
/// 误差超过 [`ServoConfig::tracking_window`] 且超时即返回 `Err`。
fn wait_tracking_ready<const N: usize>(
    state: &RwLock<RobotState>,
    servo: &ServoConfig,
    target: &[f64; N],
) -> RobotResult<()> {
    let start = Instant::now();
    let max_wait = Duration::from_millis(servo.tracking_timeout_ms);

    loop {
        if let Some(alarm) = state_alarm(state) {
            return Err(alarm);
        }

        // 如果没有新鲜的状态推送，直接放行，让外层的 for 循环依靠底部的 sleep(8ms) 去强制限速。
        let Some(q) = fresh_joint_rad::<N>(state) else {
            return Ok(());
        };

        let mut max_err = 0.0_f64;
        for k in 0..N {
            let d = (target[k] - q[k]).abs();
            if d > max_err { max_err = d; }
        }
                
        // 误差超过 tracking_window（默认 0.15 rad ≈ 8.6°）就等，防止指令超车太多
        if max_err > servo.tracking_window {
            if start.elapsed() > max_wait {
                return Err(RobotException::CommandException(format!(
                    "跟踪误差 {:.3} rad 持续 {}ms（阈值 {:.3}）",
                    max_err, servo.tracking_timeout_ms, servo.tracking_window
                )));
            }
            sleep(Duration::from_millis(1));
            continue;
        }
        return Ok(());
    }
}

/// 闭环排空：实际关节角进入 `drain_tolerance` 才算跑完（自由函数）。
///
/// 优先读状态推送；推送不新鲜时（例如官方虚拟实机根本不广播）用 TCP `get_joint_pos`
/// 兜底（10ms 一次，与推送同节奏）。两种通道都拿不到数据时返回**错误**而不是 `Ok`——
/// 把"无法确认到位"当成"已经到位"，上层就会打印一个假的执行成功。
fn wait_drain<const N: usize>(
    robot: &mut RobotImpl<N>,
    state: &RwLock<RobotState>,
    servo: &ServoConfig,
    last_target: &[f64; N],
) -> RobotResult<()>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    let start = Instant::now();
    let max_wait = Duration::from_secs(servo.drain_timeout_secs);
    let mut saw_fresh = false;
    let mut saw_tcp = false;

    loop {
        if let Some(alarm) = state_alarm(state) {
            return Err(alarm);
        }

        let current = match fresh_joint_rad::<N>(state) {
            Some(q) => {
                saw_fresh = true;
                Some(q)
            }
            None => {
                // 推送不可用 → TCP 兜底；读到数据也算"有证据"，不再直接判失败
                let q = tcp_joint_rad::<N>(robot);
                if q.is_some() {
                    saw_tcp = true;
                }
                q
            }
        };

        match current {
            Some(q) => {
                let mut max_err = 0.0_f64;
                for k in 0..N {
                    max_err = max_err.max((last_target[k] - q[k]).abs());
                }
                if max_err < servo.drain_tolerance {
                    return Ok(());
                }
            }
            None => {
                // 两种通道都拿不到数据：不能假装收尾成功
                if !saw_fresh && !saw_tcp {
                    return Err(RobotException::CommandException(
                        "排空阶段既没有 UDP 状态、也读不到 TCP 关节角，无法确认是否到位".to_string(),
                    ));
                }
            }
        }

        if start.elapsed() > max_wait {
            return Err(RobotException::CommandException(format!(
                "排空超时 {}s",
                servo.drain_timeout_secs
            )));
        }
        sleep(Duration::from_millis(10));
    }
}

impl<T, const N: usize> JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
    Self: Joints<N> + EndPoint,
{
    /// 连接指定 IP 的 JAKA 控制器并创建机器人对象。
    ///
    /// 构造函数会初始化默认坐标系、速度/加速度限制，并使用较保守的
    /// `0.05` 缩放作为默认运动倍率。
    ///
    /// **控制器不可达时不 panic**：签名固定为 `-> Self`（调用点太多，不能改成
    /// `-> RobotResult<Self>`），所以建连失败只打印一行 `[驱动]` 告警，对象照常返回，
    /// 之后每条命令都直接返回链路错误。失败原因用 [`Self::connection_error`] 查询，
    /// 上层据此在进入任何操作前把"连不上"变成可读错误。
    pub fn new(ip: &str) -> Self {
        let robot_state = NetWork::state_connect(ip);
        let mut robot = Self {
            marker: PhantomData,
            // `RobotImpl::new` 内部走 `NetWork::try_new`：建连失败返回一条"未建连"的
            // 通道并把原因记进进程级槽位（`NetWork::new` 不返回 `Err`），
            // 因此这里不会 panic，也不会把失败静默吞掉。
            robot_impl: RobotImpl::new(ip),
            robot_state,
            before_observers: control_observers(),
            after_observers: control_observers(),
            is_moving: false,
            // 默认不采样，由上层用 `set_sample_sink` 注入
            sample_sink: None,
            // 先假设支持 wait_complete，失败一次后自动回退轮询
            wait_complete_unsupported: false,
            // 默认参数与硬编码时的取值一致，上层可用 set_servo_config 覆盖
            servo: ServoConfig::default(),
            coord: OverrideOnce::new(Coord::OCS),
            max_vel: OverrideOnce::new(Self::JOINT_VEL_BOUND),
            max_acc: OverrideOnce::new(Self::JOINT_ACC_BOUND),
            max_cartesian_vel: OverrideOnce::new(Self::CARTESIAN_VEL_BOUND),
            max_cartesian_acc: OverrideOnce::new(Self::CARTESIAN_ACC_BOUND),
            max_rotation_vel: OverrideOnce::new(Self::ROTATION_VEL_BOUND),
            max_rotation_acc: OverrideOnce::new(Self::ROTATION_ACC_BOUND),
        };
        robot.set_scale(0.05);
        robot
    }

    /// 命令通道（10001）建连失败的原因；`None` = 建连成功。
    ///
    /// 为什么要有这个查询：`new` 的签名是 `-> Self`，建连失败没法通过返回值传播，
    /// 驱动只能把原因记下来。上层（应用层 `session.rs`）在建连后立即查一次，
    /// 把"连不上"变成可读错误回菜单，而不是带着一条断链继续下发命令。
    ///
    /// 返回的是"最近一次建连结果"，成功建连会把它清成 `None`。
    pub fn connection_error(&self) -> Option<String> {
        crate::network::cmd_connect_error()
    }

    /// 状态通道（10000）连接失败的原因；`None` = 已连上（或从未失败过）。
    ///
    /// 状态通道不通**不致命**：新鲜度判据（`is_fresh` / `recv_at`）自然失效，
    /// 上层会降级走 TCP 查询。这个查询只用来解释"为什么没有推送"。
    pub fn state_connection_error(&self) -> Option<String> {
        crate::network::state_connect_error()
    }

    /// 设置下一次运动命令使用的坐标系。
    pub fn set_coord(&mut self, coord: Coord) {
        self.coord.set(coord);
    }

    /// 设置伺服模式滤波器（协议 §8.5）。
    ///
    /// ⚠️ 协议明确要求**先退出 servo 模式再设置**；本方法只负责发命令，
    /// 调用方必须保证当前不在 `servo_move` 会话里。
    ///
    /// - `filter_type`：0 不滤波 / 1 关节空间一阶低通 / 2 关节空间非线性 /
    ///   3 关节空间多阶均值 / 4 笛卡尔空间非线性 / 5 速度前瞻；
    /// - `lpf_cf`：仅 `filter_type = 1` 使用，截止频率（Hz）。
    ///
    /// 返回回执状态，由调用方检查 `error_code`（控制器可能因为"还在伺服模式"而拒绝）。
    pub fn set_servo_move_filter(
        &mut self,
        filter_type: u8,
        lpf_cf: Option<f64>,
    ) -> RobotResult<SetServoMoveFilterState> {
        self.robot_impl
            ._set_servo_move_filter(SetServoMoveFilterData { filter_type, lpf_cf })
    }

    /// 按比例缩放关节和笛卡尔空间的速度、加速度限制。
    pub fn set_scale(&mut self, scale: f64) {
        // 校验并夹住 scale：传入 0 会让所有速度上限变成 0，传入负数会得到负上限，
        // 传入 >1 会超过硬件规格。这里夹到 (0,1] 并告警，非法值回退到 0.05。
        let scale = if !scale.is_finite() || scale <= 0.0 {
            eprintln!("[set_scale] 非法倍率 {}，已回退到 0.05", scale);
            0.05
        } else if scale > 1.0 {
            eprintln!("[set_scale] 倍率 {} 超过 1.0，已夹到 1.0", scale);
            1.0
        } else {
            scale
        };
        self.max_vel.set(Self::JOINT_VEL_BOUND.map(|v| v * scale));
        self.max_acc.set(Self::JOINT_ACC_BOUND.map(|v| v * scale));
        self.max_cartesian_vel
            .set(Self::CARTESIAN_VEL_BOUND * scale);
        self.max_cartesian_acc
            .set(Self::CARTESIAN_ACC_BOUND * scale);
        // 姿态限位同样跟随 scale：否则这两个字段是"死配置"，MoveL 的角速度预算没有意义
        // （方案 4 目前完全不约束姿态速度）。
        self.max_rotation_vel.set(Self::ROTATION_VEL_BOUND * scale);
        self.max_rotation_acc.set(Self::ROTATION_ACC_BOUND * scale);
    }

    /// 用 mm/s、mm/s² 直接设置笛卡尔速度/加速度（覆盖 `set_scale` 推出的默认值）。
    ///
    /// `set_scale` 推出的 MoveL 速度是 `scale × 3.5 m/s`，与 MoveJ 的 `scale × 210°/s`
    /// 差了约 4 倍（实测方案 4 的 J1 峰值 1.83 rad/s），所以需要这条独立入口。
    /// 非法输入返回 `Err`；速度会被夹到 `CARTESIAN_VEL_BOUND`。
    pub fn set_cartesian_speed(&mut self, speed_mm_s: f64, accel_mm_s2: f64) -> RobotResult<()> {
        if !(speed_mm_s.is_finite() && speed_mm_s > 0.0) {
            return Err(RobotException::CommandException(format!(
                "非法笛卡尔速度 {} mm/s",
                speed_mm_s
            )));
        }
        if !(accel_mm_s2.is_finite() && accel_mm_s2 > 0.0) {
            return Err(RobotException::CommandException(format!(
                "非法笛卡尔加速度 {} mm/s²",
                accel_mm_s2
            )));
        }
        let upper = Self::CARTESIAN_VEL_BOUND * 1000.0;
        self.max_cartesian_vel
            .set((speed_mm_s / 1000.0).min(upper / 1000.0));
        self.max_cartesian_acc
            .set(accel_mm_s2 / 1000.0);
        Ok(())
    }
}

impl<T, const N: usize> Robot for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    type State = RobotState;
    const CONTROL_PERIOD: f64 = 1. / JAKA_FREQUENCY;

    fn version() -> String {
        format!("JAKA Robot v{JAKA_VERSION}")
    }
    fn read_state(&mut self) -> RobotResult<Self::State> {
        // 锁中毒时 `unwrap()` 会 panic，统一用 `into_inner()` 容错
        Ok(self
            .robot_state
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone())
    }
    fn init(&mut self) -> RobotResult<()> {
        self.robot_impl._power_on()?.into()
    }
    fn shutdown(&mut self) -> RobotResult<()> {
        self.robot_impl._power_off()?.into()
    }
    fn enable(&mut self) -> RobotResult<()> {
        let _ = self.robot_impl._power_on()?;
        self.robot_impl._enable()?.into()
    }
    fn disable(&mut self) -> RobotResult<()> {
        self.robot_impl._disable()?.into()
    }
    fn is_moving(&mut self) -> RobotResult<bool> {
        // 语义：只表示"阻塞式运动（move_to / servo）是否还在进行"。
        // 非阻塞指令（move_to_with_tol / move_joint_non_blocking）不置位，
        // 所以方案 4 不能用 waiting_for_finish 判断结束，必须自己轮询到位。
        // 另外这里依赖 `curr_tcp_trans_vel > 0.1` 推断，队列里还有混合段时可能提前返回 false。
        if self.is_moving {
            self.is_moving = self.robot_impl._get_data()?.curr_tcp_trans_vel > 0.1;
        }
        Ok(self.is_moving)
    }
    fn waiting_for_finish(&mut self) -> RobotResult<()> {
        while self.is_moving()? {
            sleep(Duration::from_millis(100));
        }
        Ok(())
    }
    fn stop(&mut self) -> RobotResult<()> {
        let result: RobotResult<()> = self.robot_impl._stop_program()?.into();
        if result.is_ok() {
            self.is_moving = false;
        }
        result
    }
    fn clear_emergency_stop(&mut self) -> RobotResult<()> {
        self.robot_impl._clear_error()?.into()
    }
}

impl<T, const N: usize> ControlObservation for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    fn before<H>(&mut self, observer: H) -> &mut Self
    where
        H: FnMut(&Self::State, Duration) + Send + 'static,
    {
        self.before_observers
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .push(Box::new(observer));
        self
    }

    fn after<H>(&mut self, observer: H) -> &mut Self
    where
        H: FnMut(&Self::State, Duration) + Send + 'static,
    {
        self.after_observers
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .push(Box::new(observer));
        self
    }
}

impl<T, const N: usize> Arm<N> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
    Self: Joints<N> + EndPoint,
{
    fn state(&mut self) -> RobotResult<ArmState<N>> {
        let data = self.robot_impl._get_data()?;
        Ok(data.into())
    }

    fn set_load(&mut self, load: LoadState) -> RobotResult<()> {
        let set_load_data = SetPayloadData { mass: load.m, centroid: load.x };
        self.robot_impl._set_payload(set_load_data)?.into()
    }

    /// 读取实际关节角（弧度）。优先读状态推送缓存，没有才退回 TCP 查询。
    ///
    /// 不能静默返回全 0：这个 0 会流进 `check_trajectory_safety` 和 `move_traj`，
    /// 产生"合法但错误"的轨迹。所以退回 TCP 时打印一次切换告警，
    /// 查询失败则打印错误并返回 0 值（调用方需自行判断可信度）。
    fn get_joint(&self) -> [f64; N] {
        if let Some(q) = fresh_joint_rad::<N>(&self.robot_state) {
            return q;
        }
        static WARNED: AtomicBool = AtomicBool::new(false);
        if !WARNED.swap(true, Ordering::Relaxed) {
            eprintln!("[get_joint] UDP 状态不可用，退回 TCP 查询（后续不再重复告警）");
        }
        let mut robot_impl = self.robot_impl.clone();
        match robot_impl._get_data() {
            Ok(data) => Into::<ArmState<N>>::into(data)
                .joint
                .meas
                .q
                .unwrap_or([0.; N]),
            Err(err) => {
                eprintln!("[get_joint] TCP 查询失败: {:?}", err);
                [0.; N]
            }
        }
    }
    /// 读取法兰位姿（平移米、姿态弧度）。只能走 TCP 查询，失败时打印错误并返回默认值。
    fn get_endpoint(&self) -> Pose {
        let mut robot_impl = self.robot_impl.clone();
        match robot_impl._get_data() {
            Ok(data) => Into::<ArmState<N>>::into(data)
                .flange
                .meas
                .pose
                .unwrap_or_default(),
            Err(err) => {
                eprintln!("[get_endpoint] TCP 查询失败: {:?}", err);
                Pose::default()
            }
        }
    }

    fn with_joint_vel(mut self, vel_bound: [f64; N]) -> Self {
        self.max_vel.once(vel_bound);
        self
    }
    fn with_joint_acc(mut self, acc_bound: [f64; N]) -> Self {
        self.max_acc.once(acc_bound);
        self
    }
    fn with_joint_jerk(self, _jerk_bound: [f64; N]) -> Self {
        self
    }
    fn with_torque(self, _torque_bound: [f64; N]) -> Self {
        self
    }
    fn with_torque_dot(self, _torque_dot_bound: [f64; N]) -> Self {
        self
    }

    fn with_cartesian_vel(mut self, vel_bound: f64) -> Self {
        self.max_cartesian_vel.once(vel_bound);
        self
    }
    fn with_cartesian_acc(mut self, acc_bound: f64) -> Self {
        self.max_cartesian_acc.once(acc_bound);
        self
    }
    fn with_cartesian_jerk(self, _jerk_bound: f64) -> Self {
        self
    }
    fn with_rotation_vel(mut self, vel_bound: f64) -> Self {
        self.max_rotation_vel.once(vel_bound);
        self
    }
    fn with_rotation_acc(mut self, acc_bound: f64) -> Self {
        self.max_rotation_acc.once(acc_bound);
        self
    }
    fn with_rotation_jerk(self, _jerk_bound: f64) -> Self {
        self
    }
}

impl<T, const N: usize> MoveTo<JointSpace<N>> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
    Self: Joints<N>,
{
    fn move_to(&mut self, target: [f64; N]) -> RobotResult<()> {
        if self.is_moving {
            return Err(RobotException::CommandException(
                "Robot is moving".to_string(),
            ));
        }
        let coord = self.coord.get();
        // 与 move_joint_non_blocking 保持一致：按各轴最小上限下发，
        // 而不是只看 J1（JAKA A5 的 J4~J6 上限更高，按 J1 反而更保守，但语义要统一）。
        let speed = self
            .max_vel
            .get()
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min)
            .to_degrees();
        let accel = self
            .max_acc
            .get()
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min)
            .to_degrees();
        let move_data = JointMoveData::<N> {
            joint_position: rad_to_deg(target),
            speed,
            accel,
            relflag: u8::from(coord != Coord::OCS),
        };
        self.run_blocking_move(|robot| robot._joint_move(move_data))
    }
}

impl<T, const N: usize> MoveTo<FlangeSpace> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    fn move_to(&mut self, target: Pose) -> RobotResult<()> {
        if self.is_moving {
            return Err(RobotException::CommandException(
                "Robot is moving".to_string(),
            ));
        }
        let coord = self.coord.get();
        let move_data = MoveLData {
            cart_position: pose_to_jaka_cart(target),
            speed: self.max_cartesian_vel.get() * 1000.0, // m/s -> mm/s
            accel: self.max_cartesian_acc.get() * 1000.0,
            relflag: u8::from(coord != Coord::OCS),
            tol: 0.0, // 默认不使用过渡半径
            is_block: true
        };
        self.run_blocking_move(|robot| robot._move_l(move_data))
    }
}

impl<T, const N: usize> MoveTraj<JointSpace<N>> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
    Self: Joints<N>,
{
    /// 跟随已经离散采样好的关节轨迹。
    ///
    /// 每个采样点会通过 `JointPositionControl` 的伺服通道发送。空轨迹
    /// 视为无操作；轨迹结束时会重复发送最后一个采样点并退出控制循环。
    fn move_traj(&mut self, traj: Vec<[f64; N]>) -> RobotResult<()> {
        if traj.is_empty() {
            return Ok(());
        }

        let last = *traj.last().unwrap();
        let mut iter = traj.into_iter();
        <Self as ControlWith<JointPositionControl<N>>>::control_with(self, move |_, _| {
            match iter.next() {
                Some(joint) => (joint, false),
                None => (last, true),
            }
        })
    }

    /// JAKA 驱动当前没有连续路径采样器。
    ///
    /// 如果需要从连续路径生成轨迹，请在上层先采样为离散轨迹后调用
    /// [`MoveTraj::move_traj`]，或使用 [`MoveTraj::move_waypoints`] 让 Ruckig
    /// 进行路点插值。
    fn move_path<F>(&mut self, _path: F) -> RobotResult<()>
    where
        F: Fn(f64) -> Option<[f64; N]>,
    {
        Err(RobotException::UnprocessableInstructionError(
            "JAKA has no continuous-path planner; use move_traj or move_waypoints".to_string(),
        ))
    }

    fn move_waypoints(&mut self, waypoints: Vec<[f64; N]>) -> RobotResult<()> {
        let Some(first) = waypoints.first().copied() else {
            return Ok(());
        };

        let mut ruckig = Ruckig::<N, ThrowErrorHandler>::new(None, 1. / JAKA_FREQUENCY);
        let mut input = InputParameter::new(None);
        let mut output = OutputParameter::new(None);

        // 用当前生效的上限（`set_scale` / `with_joint_vel` 之后的值），而不是 100% 限位，
        // 否则 Ruckig 会按满速插值、绕过倍率。
        input.max_velocity = DataArrayOrVec::Stack(self.max_vel.get());
        input.max_acceleration = DataArrayOrVec::Stack(self.max_acc.get());
        input.current_position = DataArrayOrVec::Stack(first);

        // 单个路点的迭代上限：防止 Ruckig 一直返回 `Working` 时死循环
        let max_ticks =
            (self.servo.drain_timeout_secs.max(5) * JAKA_FREQUENCY as u64) as usize;
        let mut dense: Vec<[f64; N]> = Vec::new();
        for target in waypoints {
            input.target_position = DataArrayOrVec::Stack(target);
            let mut ticks = 0usize;
            loop {
                // 每种结果都要有出路：只有 `Working` 继续迭代、`Finished` 收下本段，
                // 其余（Error/Emergency）与 `Err` 一律立即返回错误，
                // 否则会带着同一组输入无限循环。
                match ruckig.update(&input, &mut output) {
                    Ok(RuckigResult::Finished) => {
                        input.current_position = output.new_position.clone();
                        input.current_velocity = output.new_velocity.clone();
                        input.current_acceleration = output.new_acceleration.clone();
                        dense.push(*output.new_position.as_array().unwrap());
                        break;
                    }
                    Ok(RuckigResult::Working) => {}
                    Ok(other) => {
                        return Err(RobotException::UnprocessableInstructionError(format!(
                            "Ruckig 返回 {:?}，路点不可达或超出限位",
                            other
                        )));
                    }
                    Err(err) => {
                        return Err(RobotException::UnprocessableInstructionError(format!(
                            "Ruckig 求解失败: {:?}",
                            err
                        )));
                    }
                }
                input.current_position = output.new_position.clone();
                input.current_velocity = output.new_velocity.clone();
                input.current_acceleration = output.new_acceleration.clone();
                dense.push(*output.new_position.as_array().unwrap());
                ticks += 1;
                if ticks > max_ticks {
                    return Err(RobotException::UnprocessableInstructionError(
                        "Ruckig 在单个路点上迭代超限，已中止".to_string(),
                    ));
                }
            }
        }
        self.move_traj(dense)
    }
}

impl<T, const N: usize> ControlWith<JointPositionControl<N>> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    fn hold_command(state: &JointState<N>) -> [f64; N] {
        state
            .cmd
            .q
            .or(state.des.q)
            .or(state.meas.q)
            .unwrap_or([0.; N])
    }

    /// 使用 JAKA `servo_j` 通道执行阻塞的关节位置实时控制。
    ///
    /// # 状态读取（完全开环）
    /// 伺服循环内**不读任何 TCP 状态**。原因：`servo_j` 要求约 8ms 连续发送，
    /// 一次 `_get_data`（6.8KB）要 8~10ms，哪怕每 32 帧读一次，那一帧也会让
    /// 控制器判定失步并静默退出伺服模式（表现为“`servo_j` 返回 Ok、关节不动”）。
    /// 因此：
    /// - 闭包拿到的 `JointState.meas.q` 取自状态推送缓存（新鲜度 200ms），拿不到时为 `None`；
    /// - 采样：有推送时由记录线程直接读缓存，没有时由上层在开始/结束各记一点；
    /// - 报警：只保留 `state_alarm`（读状态缓存，零 TCP 成本）。
    ///
    /// # 命令下发
    /// - `ControlFlow::Continue((joint, false))`：下发 `servo_j(joint)`，继续循环；
    /// - `ControlFlow::Continue((joint, true))`：**先下发** `servo_j(joint)`，
    ///   再退出伺服模式；
    /// - `ControlFlow::Break(())`：**不下发**本周期命令，直接退出伺服模式。
    ///
    /// # 错误处理
    /// - `servo_j` 回执的 `error_code` 非 `"0"` 时（-8 not in servo mode /
    ///   -63 servo is not running / -31 fail to decode cmd string 等），
    ///   立即返回 `Err`，由 `servo_session` 统一 `servo_move(relflag:0)` 退出，
    ///   不会出现"静默继续 + 跑完报成功"；
    /// - `state_alarm`（状态推送写入的 `robot_state`）每帧检查，命中保护/急停/报警
    ///   立即返回 `Err`；推送不可用时该检查恒为 `None`（已知代价，见上）。
    ///
    /// # 与 `servo_stream` 的区别
    /// `servo_stream` 内部是 libjaka 的纯循环，拿不到 `my_arm_app::abort_requested()`；
    /// 本入口每帧检查中止标志，`Break(())` 即退出伺服，Ctrl+C 能立即生效。
    fn control_with_flow<F>(&mut self, mut closure: F) -> RobotResult<()>
    where
        F: FnMut(JointState<N>, Duration) -> ControlStep<[f64; N]>,
    {
        // 进入/退出/错误合并交给 servo_session；
        // 观察者只克隆 Arc，不每周期克隆整个 RobotState。
        let before_observers = self.before_observers.clone();
        let after_observers = self.after_observers.clone();
        // 伺服循环内不读任何 TCP 状态（完全开环）。
        //
        // 原因：`servo_j` 要求约 8ms 连续发送；一次 `_get_data`（6.8KB）就要 8~10ms，
        // 哪怕每 32 帧读一次，那一帧也会让控制器判定失步、静默退出伺服模式
        // （表现为 `servo_j` 返回 Ok、关节却不动）。`get_joint_pos`（约 100B）
        // 实测同样会让该帧变成 16~26ms，所以也一并去掉。
        //
        // 代价：无 TCP 采样、无 TCP 看门狗。采样靠状态推送或上层在起止各记一点；
        // 看门狗只保留下面读状态缓存的 `state_alarm`，另有 `servo_j` 的 error_code
        // 与 `servo_drain_timeout` 兜底。

        // 伺服循环节拍统计：循环内只累加，会话结束后一次性打印。
        let stats = Arc::new(Mutex::new(ServoLoopStats::default()));
        let stats_in = Arc::clone(&stats);
        // ACK 观测容器（同样跨闭包边界，会话结束后一次性打印）
        let ack_stats = Arc::new(Mutex::new(ServoAckStats::default()));
        let ack_stats_in = Arc::clone(&ack_stats);

        let result = self.servo_session(move |robot, robot_state, period| {
            // 帧序号：用于定位"从哪一帧开始超时"
            let mut frame: u64 = 0;
            // 上一帧到达时刻：用于"帧间隔超 1.5×周期"时告警
            let mut last_tick: Option<Instant> = None;
            // "只发不收"的计数：已发出但还没取回执的帧数。
            // 实测 RTT 中位 7.2ms、周期 8ms，同步等回执会把余量吃到只剩 0.8ms
            // → 约 1% 帧落到两拍（探针组 A：间隔 p95 16.39ms）。
            // "发完就走、下一帧开头再取上一帧回执"之后：间隔 p95 8.27ms（探针组 B）。
            let mut unacked: usize = 0;
            // 每帧的写入时刻队列：poll 到一条回执就弹出一个，
            // 差值即"ACK 到达延迟（含 poll 预算，是上界）"。长度与 `unacked` 等价、同步增删。
            let mut pending_sent: VecDeque<Instant> = VecDeque::new();
            // 取回执的等待预算：回执通常早就到了，这里只是"顺手取走"
            let ack_budget = Duration::from_millis(2);
            let outcome: RobotResult<()> = loop {
                let tick_start = Instant::now();

                // 看门狗：每个周期先看 `robot_state` 里的
                // `protective_stop` / `emergency_stop` / `error_code`：
                // - 推送可用时：`robot_state` 由推送线程写入，零额外 TCP，本检查有效；
                // - 推送不可用时：`robot_state` 不会更新，本检查恒为 None（已知代价），
                //   此时靠 `servo_j` 的 error_code 与排空超时兜底。
                // 命中就立刻返回 Err，由 `servo_session` 统一下发 `servo_move(relflag:0)`
                // 退出伺服模式，而不是继续把一个已经报错的机器人推到底。
                if let Some(alarm) = state_alarm(&robot_state) {
                    break Err(alarm);
                }

                // **帧首**取上一帧的 `servo_j` 回执：错误检测延后一帧，
                // 但发送路径完全不等往返。取到的回执（正常情况早已到达）几乎零成本；
                // 没到就留给下个周期，绝不在这里阻塞。
                if unacked > 0 {
                    match robot._servo_j_poll(ack_budget) {
                        Some(result) => {
                            unacked -= 1;
                            // 观测：本帧回执的到达延迟
                            let sent_at = pending_sent.pop_front();
                            if let Ok(mut st) = ack_stats_in.lock() {
                                match sent_at {
                                    Some(t0) => st.lat_us.push(t0.elapsed().as_secs_f64() * 1e6),
                                    None => st.missing_sent_at += 1,
                                }
                            }
                            match result {
                                Ok(state) => {
                                    // 观测：协议 §8.3 的伺服队列深度
                                    if let Ok(mut st) = ack_stats_in.lock() {
                                        st.que.push(state.que_num);
                                    }
                                    if state.error_code != "0" && !state.error_code.is_empty() {
                                        // 失败时把回执明细打全：
                                        // `cmdName` 有值 = 带命令名的正常应答；为 None 且报文很短时，
                                        // 多半是控制器解析层抛异常后回的 65B 兜底报文
                                        // （复现：控制器 Python 层一次收到两条 `servo_j`
                                        //  → `json.loads` 报 `Extra data` → 回 errorCode 1）。
                                        eprintln!(
                                            "[servo] 第 {} 帧收到非 0 回执：errorCode={} errorMsg={:?} cmdName={:?} que_num={}",
                                            frame,
                                            state.error_code,
                                            state.error_msg,
                                            state.cmd_name,
                                            state.que_num
                                        );
                                        // 两类错误分开处理：
                                        // - "控制器粘包解析异常"（0x1 / Exception: function call failed）
                                        //   只丢被粘住的那一帧命令，伺服模式没坏 → 容忍、继续下发；
                                        // - 其它错误码（-8 不在伺服模式 / -63 伺服未运行 / -31 报文解析失败）
                                        //   说明伺服状态已不可信 → 保持原行为，立即终止。
                                        if is_recoverable_servo_reject(
                                            &state.error_code,
                                            &state.error_msg,
                                        ) {
                                            let (total, consecutive) = {
                                                let mut st = ack_stats_in.lock().unwrap_or_else(
                                                    |poisoned| poisoned.into_inner(),
                                                );
                                                st.recoverable += 1;
                                                st.consecutive += 1;
                                                st.last_recoverable_frame = Some(frame);
                                                (st.recoverable, st.consecutive)
                                            };
                                            if consecutive >= MAX_CONSECUTIVE_SERVO_REJECTS
                                                || total > MAX_RECOVERABLE_SERVO_REJECTS
                                            {
                                                break Err(RobotException::CommandException(
                                                    format!(
                                                        "servo_j 持续被控制器拒绝: 0x{} ({})；\
                                                         已容忍 {} 次（连续 {} 次），判定为真故障",
                                                        state.error_code, state.error_msg, total, consecutive
                                                    ),
                                                ));
                                            }
                                            // 注意：这里**不 break**。本帧照常向下执行（时间轴推进、
                                            // 限幅追赶限制每帧最多前进 `servo_max_catchup_points` 点），
                                            // 被控制器丢弃的那 1~2 个目标点由追赶自然补回。
                                        } else {
                                            break Err(RobotException::CommandException(format!(
                                                "servo_j 被控制器拒绝: 0x{} ({})",
                                                state.error_code, state.error_msg
                                            )));
                                        }
                                    } else {
                                        // 收到正常 ACK：连续异常计数清零
                                        if let Ok(mut st) = ack_stats_in.lock() {
                                            st.consecutive = 0;
                                        }
                                    }
                                }
                                Err(err) => break Err(err),
                            }
                        }
                        // 还没到：不阻塞，下个周期再取（`unacked` 保持不变）
                        None => {}
                    }
                }

                // 把"已发未回执"的帧数交给上层：它用来判断控制器是否在正常消费指令，
                // 累积过多说明控制器没在处理（上层据此停止推进时间轴，避免积压后阶跃）。
                crate::set_servo_ack_backlog(unacked);

                // 闭包输入：**不做任何 TCP 读取**，但把 10000 推送里的最新实际关节角填进
                // `meas.q`（零 TCP 成本：只是 RwLock 读 + 新鲜度判断），供上层做"滞后冻结"。
                //
                // 上层（`exec_servo_traj`）要用"目标 - 实际"的偏差来决定是否暂停推进时间轴
                // （允许总时长延长），所以必须给出实际位置，不能给空占位。
                // 新鲜度上限由 `libjaka::set_state_fresh_ms` 配置（`execution.servo_state_fresh_ms`）：
                // 推送实测 p95 约 40ms，超过它说明状态通道已断流，这时给 `None` 让上层按
                // "实际位置未知"处理（停止推进），不要拿陈旧角度当真实值算滞后。
                let fresh_ms = crate::state_fresh_ms();
                let q_actual: Option<[f64; N]> = {
                    let st = robot_state
                        .read()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    if st.is_fresh(Duration::from_millis(fresh_ms))
                        && N <= st.joint_actual_position.len()
                    {
                        let mut q = [0.0_f64; N];
                        for (k, slot) in q.iter_mut().enumerate() {
                            // 推送里是**角度**，`JointState` 约定是**弧度**
                            *slot = st.joint_actual_position[k].to_radians();
                        }
                        Some(q)
                    } else {
                        None
                    }
                };
                let state_for_closure: JointState<N> = JointState::<N> {
                    meas: robot_behavior::JointSample {
                        q: q_actual,
                        ..Default::default()
                    },
                    ..Default::default()
                };

                // 只有真的注册了观察者时才克隆状态
                if !(observers_is_empty(&before_observers) && observers_is_empty(&after_observers)) {
                    let full_state = robot_state
                        .read()
                        .unwrap_or_else(|poisoned| poisoned.into_inner())
                        .clone();
                    notify_control_observers(&before_observers, &full_state, period);
                    let step = closure(state_for_closure, period);
                    notify_control_observers(&after_observers, &full_state, period);
                    match step {
                        ControlFlow::Continue((joint, finished)) => {
                            // `servo_j` 的 `error_code` 在**帧首** poll 时检查：
                            // 控制器拒绝（-8 not in servo mode / -63 servo is not running /
                            // -31 fail to decode cmd string 等）时立即报错，
                            // 不再“静默继续 + 跑完报成功”。
                            // 只发不收：上一帧的回执已在帧首取走，
                            // 这里只发本帧，发送路径不再等 7.2ms 的 `servo_j` 往返。
                            if let Err(err) = robot._servo_j_nowait(ServoJData::<N> {
                                joint_angles: rad_to_deg(joint),
                                relflag: 0,
                            }) {
                                break Err(err);
                            }
                            unacked += 1;
                            // 记录本帧写入时刻，供 ACK 到达延迟统计
                            pending_sent.push_back(Instant::now());
                            if finished {
                                break Ok(());
                            }
                        }
                        ControlFlow::Break(()) => break Ok(()),
                    }
                } else {
                    let step = closure(state_for_closure, period);
                    match step {
                        ControlFlow::Continue((joint, finished)) => {
                            // 同上：`servo_j` 的 `error_code` 在帧首 poll 时检查。
                            // 只发不收：上一帧的回执已在帧首取走，这里只发本帧。
                            if let Err(err) = robot._servo_j_nowait(ServoJData::<N> {
                                joint_angles: rad_to_deg(joint),
                                relflag: 0,
                            }) {
                                break Err(err);
                            }
                            unacked += 1;
                            // 记录本帧写入时刻，供 ACK 到达延迟统计
                            pending_sent.push_back(Instant::now());
                            if finished {
                                break Ok(());
                            }
                        }
                        ControlFlow::Break(()) => break Ok(()),
                    }
                }

                // 节拍补偿：每帧目标 8ms，`_servo_j` 通常 ~2ms。
                //
                // 只在**超阈值**时告警，不每帧/每 N 帧刷日志。
                //
                // 原因：曾经每 2 帧打印一行（643 帧 ≈ 320 行），`println!` 是同步写 stdout，
                // 终端渲染本身会让个别帧从 8ms 拖到 10~20ms —— 观测日志变成了抖动源。
                // 现在合并成一条告警：帧间隔 > 1.5×周期 或 本帧耗时 > 2×周期 才打印。
                //
                // 精确节拍：先 sleep 到"周期 - 2ms"，最后 2ms 自旋（自旋 ≈ 单核 25% 占用）。
                let now_tick = Instant::now();
                let elapsed = tick_start.elapsed();
                // 循环内**不做任何 IO**：同步写 stdout 本身就是抖动源。
                // 这里只把统计累加进 `ServoLoopStats`，等 `servo_session` 返回后
                // 一次性打印（见本函数末尾）。
                {
                    let gap_ms = last_tick
                        .map(|prev| now_tick.duration_since(prev).as_secs_f64() * 1000.0)
                        .unwrap_or(0.0);
                    if let Ok(mut st) = stats_in.lock() {
                        st.observe(
                            frame,
                            gap_ms,
                            elapsed.as_secs_f64() * 1000.0,
                            period.as_secs_f64() * 1000.0,
                        );
                    }
                }
                last_tick = Some(now_tick);
                frame = frame.wrapping_add(1);

                // 精确节拍：sleep 到最后 2ms，余下自旋补齐。
                // 实测把这个窗口从 2ms 加到 4ms 对帧间隔没有改善（dt 的 2~3ms 残差
                // 来自线程被内核抢占，不是 sleep 粒度），却把单核占用翻倍，所以保持 2ms。
                let spin_window = Duration::from_millis(2);
                if elapsed + spin_window < period {
                    sleep(period - elapsed - spin_window);
                }
                while tick_start.elapsed() < period {
                    std::hint::spin_loop();
                }
            };

            // 排空：会话结束前必须把还没取的回执读掉，
            // 否则它们会被 `servo_session` 的 `servo_move(relFlag:0)` 当成自己的回执读走，
            // 整条 TCP 流从此错位（后续命令表现为 `missing field len` / 读超时）。
            // 判据是**以取空为准**：只要流里还有 `servo_j` 回执就继续取，连续取不到才收工；
            // `unacked` 仅作最低期望条数、50ms 是安全上限。`unacked` 只是本地记账，
            // 控制器真实回执数可能比它多（会话退出时刻恰有一帧在途），只按它取就会漏掉这一帧。
            let drain_window = Duration::from_millis(50);
            let drained = robot._servo_j_drain(unacked, drain_window);
            if drained != unacked {
                eprintln!(
                    "[伺服] 收尾排空：期望 {} 帧、实际排空 {} 帧（窗口 {}ms，已按取空为准）",
                    unacked,
                    drained,
                    drain_window.as_millis()
                );
            }
            outcome
        });

        // 会话结束：清零积压计数，避免下一次伺服会话读到上一次的陈旧值。
        crate::set_servo_ack_backlog(0);

        // 唯一的打印点：循环已退出，不在控制通路上
        if let Ok(stats) = stats.lock() {
            stats.report(Duration::from_secs_f64(1. / JAKA_FREQUENCY));
        }
        // ACK 观测同样只在会话结束后打印一次
        if let Ok(st) = ack_stats.lock() {
            report_servo_ack(&st);
        }
        result
    }
}

impl<T, const N: usize> ControlWith<CartesianPoseControl<N>> for JakaRobot<T, N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    fn hold_command(state: &ArmState<N>) -> Pose {
        state
            .flange
            .cmd
            .pose
            .or(state.flange.des.pose)
            .or(state.flange.meas.pose)
            .unwrap_or_default()
    }

    /// 使用 JAKA `servo_p` 通道执行阻塞的笛卡尔位姿实时控制。
    ///
    /// # 状态读取（完全开环，与关节版一致）
    /// 伺服循环内**不读任何 TCP 状态**。原因：`_get_data`（6.8KB）每帧要 8~10ms，
    /// 会让 8ms 的 `servo_p` 节拍直接失步，控制器随即静默退出伺服
    /// （表现为"`servo_p` 返回 Ok、机械臂不动"）。因此：
    /// - 闭包拿到的 [`ArmState`] 是**进入伺服前读一次**的快照（占位），循环内不再刷新；
    /// - 过程采样交给上层（有推送时读缓存，没有时在起止各记一点）；
    /// - 报警只保留 `state_alarm`（读状态缓存，零 TCP 成本）；推送不可用时它恒为 `None`，
    ///   此时靠 `servo_p` 回执里的 `error_code` 兜底。
    ///
    /// # 周期
    /// 与关节版一致：`sleep(周期 - 2ms)` + 最后 2ms 自旋；sleep 精度由
    /// `servo_session` 里的 `TimerResolutionGuard` 保证。
    ///
    /// # 错误处理
    /// `servo_p` 回执的 `error_code` 非 `"0"` 时立即返回 Err，
    /// 由 `servo_session` 统一下发 `servo_move(relflag: 0)` 收尾。
    ///
    /// # 备注
    /// 目前 `move_with_json` **不使用**这个入口（方案 5 走关节版 `control_with_flow`）。
    /// 它保留给"以后想用 libjaka 内部笛卡尔伺服"的场合做备选。
    /// 本入口同样必须开环：一旦在循环里读 TCP 状态，8ms 节拍就会失步。
    fn control_with_flow<F>(&mut self, mut closure: F) -> RobotResult<()>
    where
        F: FnMut(ArmState<N>, Duration) -> ControlStep<Pose>,
    {
        // 同关节版本
        let before_observers = self.before_observers.clone();
        let after_observers = self.after_observers.clone();

        // 进入伺服前读一次完整状态，作为闭包的"占位"（循环内不再刷新）。
        // 读失败直接返回：链路都读不通时没有理由进伺服。
        // 注意这里不能调 `self.state()`——它在 `Arm<N>` 的 impl 里，而本 impl 只有
        // `[f64; N]: Serialize + Deserialize<'a>` 的约束；`robot_impl._get_data()` 是等价的底层入口。
        let boot_state: ArmState<N> = self.robot_impl._get_data()?.into();
        // 节拍统计：循环内只累加，会话结束后一次性打印（同关节版）
        let stats = Arc::new(Mutex::new(ServoLoopStats::default()));
        let stats_in = Arc::clone(&stats);

        let result = self.servo_session(move |robot, robot_state, period| {
            let mut frame: u64 = 0;
            let mut last_tick: Option<Instant> = None;
            loop {
                let tick_start = Instant::now();
                // 看门狗，同关节版本：报警/保护/急停一律先退出伺服。
                // 读的是推送线程写入的共享状态，零 TCP 成本；推送不可用时恒为 None（已知代价）。
                if let Some(alarm) = state_alarm(&robot_state) {
                    return Err(alarm);
                }

                // 闭包输入：开环后不再有真实状态，统一给"进入伺服前的快照"。
                // 若未来有闭包要读 `state.flange.meas.pose` 作为反馈，必须改成"先读一次再进循环"。
                let state_for_closure: ArmState<N> = boot_state.clone();
                let step = if observers_is_empty(&before_observers)
                    && observers_is_empty(&after_observers)
                {
                    closure(state_for_closure, period)
                } else {
                    let full_state = robot_state
                        .read()
                        .unwrap_or_else(|poisoned| poisoned.into_inner())
                        .clone();
                    notify_control_observers(&before_observers, &full_state, period);
                    let step = closure(state_for_closure, period);
                    notify_control_observers(&after_observers, &full_state, period);
                    step
                };

                match step {
                    ControlFlow::Continue((pose, finished)) => {
                        // `servo_p` 回执的 `error_code` 在这里同步检查：
                        // 控制器拒绝（不在伺服模式 / 伺服未运行等）时立即报错，
                        // 不再"静默继续 + 跑完报成功"（同关节版）。
                        let applied: RobotResult<()> = match robot._servo_p(ServoPData {
                            cat_position: pose_to_jaka_cart(pose),
                            relflag: 0,
                        }) {
                            Ok(state) => {
                                if state.error_code != "0" && !state.error_code.is_empty() {
                                    Err(RobotException::CommandException(format!(
                                        "servo_p 被控制器拒绝: 0x{} ({})",
                                        state.error_code, state.error_msg
                                    )))
                                } else {
                                    state.into()
                                }
                            }
                            Err(err) => Err(err),
                        };
                        applied?;
                        if finished {
                            return Ok(());
                        }
                    }
                    ControlFlow::Break(()) => return Ok(()),
                }

                // 循环内不做任何 IO：节拍统计只累加（同关节版）
                let now_tick = Instant::now();
                let elapsed = tick_start.elapsed();
                {
                    let gap_ms = last_tick
                        .map(|prev| now_tick.duration_since(prev).as_secs_f64() * 1000.0)
                        .unwrap_or(0.0);
                    if let Ok(mut st) = stats_in.lock() {
                        st.observe(
                            frame,
                            gap_ms,
                            elapsed.as_secs_f64() * 1000.0,
                            period.as_secs_f64() * 1000.0,
                        );
                    }
                }
                last_tick = Some(now_tick);
                frame = frame.wrapping_add(1);

                // 精确节拍：先 sleep 到"周期 - 2ms"，最后 2ms 自旋（同关节版）
                let spin_window = Duration::from_millis(2);
                if elapsed + spin_window < period {
                    sleep(period - elapsed - spin_window);
                }
                while tick_start.elapsed() < period {
                    std::hint::spin_loop();
                }
            }
        });

        // 唯一的打印点：循环已退出，不在控制通路上
        if let Ok(stats) = stats.lock() {
            stats.report(Duration::from_secs_f64(1. / JAKA_FREQUENCY));
        }
        result
    }
}

/// 将 `robot_behavior` 的位姿单位（米/弧度）转换为 JAKA 笛卡尔指令单位
/// （毫米/角度）。
fn pose_to_jaka_cart(pose: Pose) -> [f64; 6] {
    let mut cart: [f64; 6] = pose.into();
    for i in 0..3 {
        cart[i] *= 1000.0; // m -> mm
        cart[i + 3] = cart[i + 3].to_degrees(); // rad -> deg
    }
    cart
}

#[cfg(test)]
#[path = "control_flow_tests.rs"]
mod control_flow_tests;
