#![feature(adt_const_params)]
#![allow(incomplete_features)]
#![feature(generic_const_exprs)]

//! JAKA 驱动库的 crate 根：导出各机型（`jaka`）、参数（`params`）、控制层（`robot`）
//! 与底层命令层（`robot_impl`），并维护逐帧日志开关。
//!
//! 帧日志（`[req ]` / `[frame 10000]` / `[frame 10001]`）默认关闭，
//! 由应用层调用 [`set_debug_frames`] 打开；命令行环境变量不参与这个开关。

pub mod assets;
#[cfg(feature = "ffi")]
pub mod ffi;
mod jaka;
pub(crate) mod network;
mod params;
mod robot;
pub mod robot_impl;
pub mod types;

pub use jaka::*;
pub use params::*;
pub use robot::*;

// 建连预检：`JakaA5::new` 的签名不能返回错误，上层可以用它先试连一次命令通道（10001），
// 连不上就当场拿到 `Err`，不必依赖 panic。它连上即断，不能当长期连接用
// （10001 是"后连替代前连"）。
pub use network::try_connect;

// 驱动层帧日志开关：由应用层 `set_debug_frames(true)` 打开，配置项是 `execution.debug_frames`。
// 不用环境变量：`var_os(...).is_some()` 只看变量是否存在、不读值，设成 "0" 也照样生效。
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

static DEBUG_FRAMES: AtomicBool = AtomicBool::new(false);

/// 伺服通道"已发未回执"的帧数，由驱动层每帧刷新。
///
/// 正常时 0~1 帧；控制器卡顿时持续累积。上层据此判断"控制器没在处理指令"，
/// 从而停止推进目标序列（继续推进会积压，恢复后一次性消费造成目标阶跃）。
static SERVO_ACK_BACKLOG: AtomicUsize = AtomicUsize::new(0);

/// 状态推送（TCP 10000）的"新鲜"判定上限（毫秒）。
///
/// 伺服闭包用它决定 `meas.q` 该不该填：超过这个时长没有新推送就填 `None`，
/// 上层据此判断"实际位置未知"。默认 200 ms 是保守值；配置项是
/// `execution.servo_state_fresh_ms`，由应用层在建连前注入。
static STATE_FRESH_MS: AtomicU64 = AtomicU64::new(200);

/// 打开/关闭 `[frame ...]` 与 `[req ]` 的逐帧打印。
pub fn set_debug_frames(on: bool) {
    DEBUG_FRAMES.store(on, Ordering::Relaxed);
}

/// 当前是否打印逐帧日志。
pub fn debug_frames_enabled() -> bool {
    DEBUG_FRAMES.load(Ordering::Relaxed)
}

/// 设置状态推送的新鲜度上限（毫秒）。`0` 会被拒绝，保持原值。
pub fn set_state_fresh_ms(ms: u64) {
    if ms > 0 {
        STATE_FRESH_MS.store(ms, Ordering::Relaxed);
    }
}

/// 当前状态推送的新鲜度上限（毫秒）。
pub fn state_fresh_ms() -> u64 {
    STATE_FRESH_MS.load(Ordering::Relaxed)
}

/// 伺服通道"已发未回执"的帧数（供上层决定是否暂停推进时间轴）。
pub fn servo_ack_backlog() -> usize {
    SERVO_ACK_BACKLOG.load(Ordering::Relaxed)
}

/// 由驱动层每帧刷新，应用层不调用。
pub fn set_servo_ack_backlog(n: usize) {
    SERVO_ACK_BACKLOG.store(n, Ordering::Relaxed);
}

pub use robot_behavior::Pose;

#[cfg(feature = "to_py")]
#[pyo3::pymodule]
mod libjaka {
    // use pyo3::types::PyAnyMethods;
    // use robot_behavior::ArmState;
    // use std::time::Duration;

    #[pymodule_export]
    use super::ffi::to_py::PyJakaMini2;
    #[pymodule_export]
    use robot_behavior::{
        LoadState, PyArmState, PyJointSample, PyJointState, PyMotionType, PyPose, PySpatialSample,
        PySpatialState,
    };

    // #[pyo3::pyfunction]
    // fn test_closure(closure: pyo3::Py<pyo3::PyAny>) {
    //     let state = PyArmState::from(ArmState::<6>::default());
    //     let duration = Duration::from_secs_f64(0.125).as_secs_f64();
    //     let Ok((joint, is_finished)) = pyo3::Python::with_gil(|py| {
    //         closure
    //             .call1(py, (state, duration))?
    //             .bind(py)
    //             .extract::<(PyMotionType, bool)>()
    //     }) else {
    //         println!("Failed to call closure");
    //         todo!()
    //     };
    //     println!("Joint: {joint:?}, Is Finished: {is_finished}");
    // }
}
