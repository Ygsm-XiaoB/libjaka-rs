//! 控制器状态的载体：`RobotState` 结构体、`StateSerde` 编解码 trait，
//! 以及 10000 端口推送帧的解析。
//!
//! 两种输入格式都要吃得下：
//! - TCP 10000 主动推送的 JSON 整包（真机与虚拟实机，见 [`RobotState::state_from_json`]）；
//! - 老式的 `key:(v,v,...)` 逐行文本（`state_to_string` 的输出格式）。
//! 解析失败不报错，返回 `Default` 状态——上层靠 `age()` / `is_fresh()` 判断数据是否可用。
//!
//! `recv_at` / `seq` 是**本机侧**的记账字段，不参与协议序列化。

use serde::Deserialize;
use serde_json::Value;
use std::{any::type_name, fmt::Debug};

use serde_repr::{Deserialize_repr, Serialize_repr};

pub trait StateSerde {
    fn state_from_str(s: &str) -> Self;
    fn state_to_string(&self) -> String;

    /// 收到一包广播后打时间戳。
    ///
    /// 默认空实现，只有 `RobotState` 覆盖它。
    /// 上层判断"有没有数据、数据旧不旧"依赖它：不能靠"J1/J2 是否非 0"这类启发式，
    /// 那既会误判（机器人真在零位），也检测不到"数据陈旧"（状态线程挂掉后旧值一直有效）。
    fn touch(&mut self) {}
}

/// 从 `(v)` 这类文本里剥出括号内的内容；没有括号就原样返回（去掉首尾空白）。
///
/// 文本帧的数组/枚举值都是 `(...)` 包起来的（见 `state_to_string`），
/// 但坏报文可能连括号都没有——按切片下标切（`&s[1..s.len() - 1]`）遇到空串或
/// 多字节字符会直接 panic，所以统一走这里。
fn strip_parens(s: &str) -> &str {
    let text = s.trim();
    match text.strip_prefix('(').and_then(|rest| rest.strip_suffix(')')) {
        Some(inner) => inner,
        None => text,
    }
}

/// 枚举的文本编解码：括号里是 bincode 编出来的单个 `u8`。
///
/// 解析失败一律取 `Self::default()`（本模块的契约是"解析失败不报错"）：
/// 括号缺失、内容不是数字、数字不是合法枚举值，都不 panic——
/// 这条路径跑在状态线程里，一帧坏报文不该把读线程带崩。
/// 用到本宏的枚举都必须实现 `Default`。
macro_rules! impl_state_serde {
    (enum $name:ty) => {
        impl StateSerde for $name {
            fn state_from_str(s: &str) -> Self {
                let body = strip_parens(s);
                let Ok(value) = body.trim().parse::<u8>() else {
                    return Self::default();
                };
                // bincode 收不下的枚举值（未定义）同样回退默认值
                bincode::deserialize(&[value]).unwrap_or_default()
            }
            fn state_to_string(&self) -> String {
                // 单个 `u8` 的编码不会失败；万一失败也只回空串，不 panic
                bincode::serialize(self)
                    .ok()
                    .and_then(|bytes| String::from_utf8(bytes).ok())
                    .unwrap_or_default()
            }
        }
    };
}

#[derive(Debug, Default, Clone)]
pub struct RobotState {
    pub joint_actual_position: [f64; 9],
    pub actual_position: [f64; 9],
    pub din: BigArray<bool, 64>,
    pub dout: BigArray<bool, 64>,
    pub ain: [[f64; 16]; 1],
    pub aout: [[f64; 16]; 1],
    pub tio_din: [bool; 8],
    pub tio_dout: [bool; 8],
    pub tio_ain: [f64; 1],
    pub task_state: TaskState,
    pub homed: [f64; 9],
    pub task_mode: TaskMode,
    pub interp_mode: InterpState,
    pub enabled: [bool; 1],
    pub paused: [bool; 1],
    pub rapidrate: [bool; 1],
    pub current_tool_id: [bool; 1],
    pub protective_stop: [bool; 1],
    pub on_soft_limit: [bool; 1],
    pub emergency_stop: [bool; 1],
    pub drag_near_limit: [[bool; 6]; 1],
    pub error_code: String,      // 控制器错误码，已归一化：十六进制转十进制、信息段返回 "0"
    pub error_msg: String,       // 控制器错误描述原文

    /// 本机收到该状态的时间（不参与协议序列化，只用于新鲜度判断）。
    ///
    /// 用 `Option<Instant>`：`Instant` 没有 `Default`，而 `RobotState` 需要 `Default`。
    /// 只有 10000 状态线程在写入前会调用 `touch()` 赋值。
    pub recv_at: Option<std::time::Instant>,

    /// 推送包序号：每解析完一包 +1。
    ///
    /// 记录端目前仍按"关节值变化才写"落盘，**暂未使用**本字段；
    /// 保留它是因为"每包都落"只需比较序号即可实现，将来切换不必再改驱动层。
    pub seq: u64,
}

impl RobotState {
    /// 距离上次收到广播的时长；从未收到过则是 `None`。
    pub fn age(&self) -> Option<std::time::Duration> {
        self.recv_at.map(|t| t.elapsed())
    }

    /// 状态是否新鲜：收到过广播且未超过 `max_age`。
    pub fn is_fresh(&self, max_age: std::time::Duration) -> bool {
        matches!(self.age(), Some(age) if age <= max_age)
    }

    /// 关节读数是否可用：J1~J6 都是有限数（不是 NaN、也不是 ±inf）。
    ///
    /// **不看数值是否为 0**：J1≈J2≈0 是合法姿态（回零后、出厂零位附近都这样），
    /// 按"关节角全 0 就无效"判会把真实推送当成坏包丢掉；而真正的坏包
    /// （全 0 的默认状态）靠 `recv_at` / `is_fresh` 就能识别出来——数值判据本身就是错的判据。
    ///
    /// 三个判据的分工，不要混用：
    /// - "数据新不新" → [`Self::is_fresh`] / `recv_at`（只看时间，不看数值）；
    /// - "有没有收到过包" → `recv_at.is_some()`；
    /// - "这组数能不能用" → 本方法。
    ///
    /// `joint_actual_position` 是 `[f64; 9]`，而 10000 端口只推 6 维、其余补 0
    /// （见 `fill_f64_array`），所以只判前 6 位。
    pub fn has_valid_joints(&self) -> bool {
        self.joint_actual_position[..6]
            .iter()
            .all(|value| value.is_finite())
    }

    /// 解析 TCP 10000 端口推送的 JSON 帧。
    ///
    /// 实测字段与项目结构体差异很大（关节只有 6 维、`din`/`dout` 是 144 个 int、
    /// `rapidrate` 是 f64、字段名是 `interp_state` 而不是 `interp_mode`），
    /// 所以这里**只取上层真正会读的字段**，其余保持 `Default`：
    /// - `joint_actual_position` / `actual_position`：`fresh_joint_rad`、`_get_data` 兜底用；
    /// - `errcode` / `errmsg`：`state_alarm` 与 `move_with_json` 的报警判断用；
    /// - `enabled` / `paused` / `rapidrate` / `current_tool_id`（Bool/Int → `[bool; 1]`）；
    /// - `protective_stop` / `emergency_stop`：伺服看门狗拦截用；
    /// - `task_state` / `interp_state`：枚举。
    ///
    /// 未解析的字段（`din` / `dout` / `ain` / `aout` / `homed` / `drag_near_limit` 等）
    /// 目前全库没有读取点，且长度与结构体不一致，等真正要用时再补。
    fn state_from_json(s: &str) -> Self {
        let mut state = RobotState::default();
        let Ok(frame) = serde_json::from_str::<PushFrame>(s) else {
            return state;
        };
        state.joint_actual_position = fill_f64_array(&frame.joint_actual_position);
        state.actual_position = fill_f64_array(&frame.actual_position);
        if let Some(code) = frame.errcode.as_ref().and_then(Value::as_str) {
            state.error_code = normalize_errcode(code);
        }
        if let Some(msg) = frame.errmsg.as_deref() {
            state.error_msg = msg.to_string();
        }
        state.enabled = [frame.enabled];
        state.paused = [frame.paused];
        state.rapidrate = [frame.rapidrate];
        state.current_tool_id = [frame.current_tool_id];
        state.protective_stop = [frame.protective_stop];
        state.emergency_stop = [frame.emergency_stop];
        if let Some(task) = frame.task_state {
            state.task_state = match task {
                2 => TaskState::PowerOn,
                3 => TaskState::Disable,
                4 => TaskState::Enable,
                _ => TaskState::PowerOff,
            };
        }
        if let Some(interp) = frame.interp_state {
            state.interp_mode = match interp {
                1 => InterpState::Loading,
                2 => InterpState::Pause,
                3 => InterpState::Running,
                _ => InterpState::Idle,
            };
        }
        state
    }
}

#[derive(Debug, Clone)]
pub struct BigArray<T, const N: usize>([T; N]);

impl<T, const N: usize> Default for BigArray<T, N>
where
    T: Default + Clone + Copy,
{
    fn default() -> Self {
        BigArray([T::default(); N])
    }
}

#[derive(Debug, Default, Serialize_repr, Deserialize_repr, Clone)]
#[repr(u8)]
pub enum TaskState {
    #[default]
    PowerOff = 1,
    PowerOn = 2,
    Disable = 3,
    Enable = 4,
}
impl_state_serde!(enum TaskState);

#[derive(Debug, Default, Serialize_repr, Deserialize_repr, Clone)]
#[repr(u8)]
pub enum TaskMode {
    #[default]
    Manal = 1,
    Auto = 2,
    Guiding = 3,
}
impl_state_serde!(enum TaskMode);

#[derive(Debug, Default, Serialize_repr, Deserialize_repr, Clone)]
#[repr(u8)]
pub enum InterpState {
    #[default]
    Idle = 0,
    Loading = 1,
    Pause = 2,
    Running = 3,
}
impl_state_serde!(enum InterpState);

impl StateSerde for f64 {
    /// 文本形态是十进制浮点；单元素数组 `(0.0,)` 拆出来的元素带一个尾逗号。
    ///
    /// 按本模块契约：解析不了就取 `0.0`，不 panic（坏报文只让这个字段变成默认值）。
    fn state_from_str(s: &str) -> Self {
        let text = s.trim();
        // 单元素数组 `tio_ain:(0.0,)`：剥掉外层括号后仍剩一个尾逗号，先去掉它再解析
        let text = text.strip_suffix(',').unwrap_or(text).trim();
        text.parse().unwrap_or_default()
    }

    fn state_to_string(&self) -> String {
        self.to_string()
    }
}

impl StateSerde for bool {
    fn state_from_str(s: &str) -> Self {
        match s {
            "0" => false,
            "1" => true,
            _ => {
                print!("Invalid bool value: {s}");
                false
            }
        }
    }

    fn state_to_string(&self) -> String {
        if *self { "1" } else { "0" }.to_string()
    }
}

impl<T, const N: usize> StateSerde for [T; N]
where
    T: StateSerde + Debug + Copy + Clone + Default,
{
    /// 文本形态是 `(a,b,c)`。元素数不足按 `T::default()` 补齐、多余的丢弃。
    ///
    /// 为什么补齐而不是报错/panic：本模块契约是"解析失败不报错，返回 Default 状态"，
    /// 而这条路径跑在状态线程里，一帧长度不符的报文不该把读线程带崩
    /// （原先是 `try_into().unwrap_or_else(panic!)`）。
    fn state_from_str(s: &str) -> Self {
        println!("[{}; {}] from {}", type_name::<T>(), N, s);
        let inner = strip_parens(s);
        if N == 1 {
            // 单元素数组：括号里整段就是唯一元素，它可能又是一层 `(...)`
            // （`ain:((0.0,...))` 这种嵌套），所以**不能**先按逗号切再交给 T。
            return [T::state_from_str(inner); N];
        }
        let mut out = [T::default(); N];
        for (slot, text) in out.iter_mut().zip(inner.split(',')) {
            *slot = T::state_from_str(text);
        }
        out
    }

    fn state_to_string(&self) -> String {
        let data = self
            .iter()
            .map(StateSerde::state_to_string)
            .collect::<Vec<String>>()
            .join(",");
        format!("({data})")
    }
}

impl<T, const N: usize> StateSerde for BigArray<T, N>
where
    T: StateSerde + Debug + Copy + Clone + Default,
{
    fn state_from_str(s: &str) -> Self {
        let data = <[T; N]>::state_from_str(s);
        BigArray(data)
    }

    fn state_to_string(&self) -> String {
        self.0.state_to_string()
    }
}

/// 10000 端口推送帧的"只取所需字段"结构。
///
/// 每帧都按强类型解码，不解析成 `serde_json::Value` 建整棵 DOM：125Hz 下那笔分配开销很明显。
/// 未声明的字段由 serde 直接跳过（`IgnoredAny`），不建叶子节点——字段裁剪后单包约 759B，
/// 解析路径也因此稳定下来。
#[derive(Debug, Default, serde::Deserialize)]
struct PushFrame {
    #[serde(default)]
    joint_actual_position: Vec<f64>,
    #[serde(default)]
    actual_position: Vec<f64>,
    /// `errcode` 可能是 `"0x0"` 字符串，也可能是数字，用 `Value` 兜住两种形态。
    #[serde(default)]
    errcode: Option<Value>,
    #[serde(default)]
    errmsg: Option<String>,
    #[serde(default, deserialize_with = "push_flag")]
    enabled: bool,
    #[serde(default, deserialize_with = "push_flag")]
    paused: bool,
    #[serde(default, deserialize_with = "push_flag")]
    rapidrate: bool,
    #[serde(default, deserialize_with = "push_flag")]
    current_tool_id: bool,
    #[serde(default, deserialize_with = "push_flag")]
    protective_stop: bool,
    #[serde(default, deserialize_with = "push_flag")]
    emergency_stop: bool,
    #[serde(default)]
    task_state: Option<u64>,
    #[serde(default)]
    interp_state: Option<u64>,
}

/// 把 Bool 或数字都当标志位：数字非 0 视为 `true`。
fn push_flag<'de, D>(deserializer: D) -> Result<bool, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let value = Value::deserialize(deserializer)?;
    Ok(match value {
        Value::Bool(flag) => flag,
        Value::Number(number) => number.as_f64().map(|v| v != 0.0).unwrap_or(false),
        _ => false,
    })
}

/// 把推送里的 6 维数组塞进项目结构体的 `[f64; 9]`：缺位补 0，多位丢弃。
///
/// 10000 端口推送的 `joint_actual_position` / `actual_position` 都是 6 维，
/// 直接按长度解析会 panic。
fn fill_f64_array(values: &[f64]) -> [f64; 9] {
    let mut out = [0.0_f64; 9];
    for (slot, value) in out.iter_mut().zip(values.iter()) {
        *slot = *value;
    }
    out
}

/// `errcode` 归一化：`"0x0"` → `"0"`，其余原样返回。
///
/// `state_alarm` 用 `error_code != "0"` 判报警，若把十六进制的 `"0x0"` 直接塞进去，
/// 机器人静止时也会每帧报"控制器报警"。
fn normalize_errcode(raw: &str) -> String {
    let trimmed = raw.trim();
    let hex = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"));
    match hex {
        Some(hex) => match u64::from_str_radix(hex, 16) {
            // `0x98xxxx` 是控制器的"信息/提示"段，
            // 例如 `0x983099` = "[983099] The robot has been powered on ."。
            // 它不是错误码（协议的 13 个错误码是 0x0~0xD），若原样返回，
            // 每次上电后都会被 `state_alarm` 当成报警，直接拦住轨迹执行。
            Ok(value) if (value >> 16) == 0x98 => "0".to_string(),
            Ok(value) => value.to_string(),
            Err(_) => trimmed.to_string(),
        },
        None => trimmed.to_string(),
    }
}

impl StateSerde for RobotState {
    fn state_from_str(s: &str) -> Self {
        // 10000 端口推送的是 JSON（实测以 `{"len":` 开头）。
        // 若按下面的 `key:value` 文本解析，JSON 会一路落到 `_ => ()`，
        // 得到一个"全 0 但新鲜"的状态——比解析失败更危险，所以先按首字符分流。
        if s.trim_start().starts_with('{') {
            return Self::state_from_json(s);
        }
        let mut state = RobotState::default();
        let parts = s.split('\n');
        for part in parts {
            // 没有冒号的行（尾部空行、控制器塞进来的提示文本）直接跳过：
            // 本模块的契约是"解析失败不报错，返回 Default 状态"，
            // 不能因为一行杂物就把状态线程带崩（原先是 `split_once(..).unwrap()`）。
            let Some((key, value)) = part.split_once(':') else {
                continue;
            };
            match key {
                "joint_actual_position" => {
                    state.joint_actual_position = <[f64; 9]>::state_from_str(value);
                }
                "actual_position" => state.actual_position = <[f64; 9]>::state_from_str(value),
                "din" => state.din = BigArray::<bool, 64>::state_from_str(value),
                "dout" => state.dout = BigArray::<bool, 64>::state_from_str(value),
                "ain" => state.ain = <[[f64; 16]; 1]>::state_from_str(value),
                "aout" => state.aout = <[[f64; 16]; 1]>::state_from_str(value),
                "tio_din" => state.tio_din = <[bool; 8]>::state_from_str(value),
                "tio_dout" => state.tio_dout = <[bool; 8]>::state_from_str(value),
                "tio_ain" => state.tio_ain = <[f64; 1]>::state_from_str(value),
                "task_state" => state.task_state = TaskState::state_from_str(value),
                "homed" => state.homed = <[f64; 9]>::state_from_str(value),
                "task_mode" => state.task_mode = TaskMode::state_from_str(value),
                "interp_mode" => state.interp_mode = InterpState::state_from_str(value),
                "enabled" => state.enabled = <[bool; 1]>::state_from_str(value),
                "paused" => state.paused = <[bool; 1]>::state_from_str(value),
                "rapidrate" => state.rapidrate = <[bool; 1]>::state_from_str(value),
                "current_tool_id" => state.current_tool_id = <[bool; 1]>::state_from_str(value),
                "protective_stop" => state.protective_stop = <[bool; 1]>::state_from_str(value),
                "on_soft_limit" => state.on_soft_limit = <[bool; 1]>::state_from_str(value),
                "emergency_stop" => state.emergency_stop = <[bool; 1]>::state_from_str(value),
                "drag_near_limit" => {
                    state.drag_near_limit = <[[bool; 6]; 1]>::state_from_str(value);
                }
                "errorCode" => state.error_code = value.trim().to_string(),
                "errorMsg" => state.error_msg = value.trim().to_string(),
                _ => (),
            }
        }
        state
    }

    fn state_to_string(&self) -> String {
        format!(
            "joint_actual_position:{}",
            self.joint_actual_position.state_to_string()
        ) + &format!("actual_position:{}", self.actual_position.state_to_string())
            + &format!("din:{}", self.din.state_to_string())
            + &format!("dout:{}", self.dout.state_to_string())
            + &format!("ain:{}", self.ain.state_to_string())
            + &format!("aout:{}", self.aout.state_to_string())
            + &format!("tio_din:{}", self.tio_din.state_to_string())
            + &format!("tio_dout:{}", self.tio_dout.state_to_string())
            + &format!("tio_ain:{}", self.tio_ain.state_to_string())
            + &format!("task_state:{}", self.task_state.state_to_string())
            + &format!("homed:{}", self.homed.state_to_string())
            + &format!("task_mode:{}", self.task_mode.state_to_string())
            + &format!("interp_mode:{}", self.interp_mode.state_to_string())
            + &format!("enabled:{}\n", self.enabled.state_to_string())
            + &format!("paused:{}\n", self.paused.state_to_string())
            + &format!("rapidrate:{}\n", self.rapidrate.state_to_string())
            + &format!(
                "current_tool_id:{}\n",
                self.current_tool_id.state_to_string()
            )
            + &format!(
                "protective_stop:{}\n",
                self.protective_stop.state_to_string()
            )
            + &format!("on_soft_limit:{}\n", self.on_soft_limit.state_to_string())
            + &format!("emergency_stop:{}\n", self.emergency_stop.state_to_string())
            + &format!("drag_near_limit:{}", self.drag_near_limit.state_to_string())
    }

    /// 状态线程每解析完一包就调用一次，记录本机接收时刻。
    fn touch(&mut self) {
        self.recv_at = Some(std::time::Instant::now());
        // 包序号 +1：记录线程用它识别"新包"，实现"每包都落"
        self.seq = self.seq.wrapping_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_state_serde() {
        let state_str = r"joint_actual_position:(0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0)
actual_position:(0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0)
din:(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0)
dout:(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0)
ain:((0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0))
aout:((0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0))
tio_din:(0,0,0,0,0,0,0,0)
tio_dout:(0,0,0,0,0,0,0,0)
tio_ain:(0.0,)
task_state:(1)
homed:(0,0,0,0,0,0,0,0,0)
task_mode:(1)
interp_mode:(1)
enabled:(0)
paused:(0)
rapidrate:(1.0)
current_tool_id:(0)
protective_stop:(0)
on_soft_limit:(0)
emergency_stop:(0)
drag_near_limit:((0,0,0,0,0,0))";
        let _ = RobotState::state_from_str(state_str);
    }

    #[test]
    fn test_state_from_json() {
        // 取自 2026-11-02 真机 TCP 10000 实抓包（已删去无用字段）。
        let json = r#"{"len": 8515, "errcode": "0x0", "errmsg": "",
            "joint_actual_position": [270.0802, 119.95176, -120.50131, 89.77836, 90.04793, 22.62322],
            "actual_position": [115.98707127591197, -265.936351748459, 379.94114678648674,
                                179.2697076325101, -0.25240658927771525, 157.45826591200884],
            "enabled": false, "paused": false, "rapidrate": 1.0,
            "current_tool_id": 0, "protective_stop": 0, "emergency_stop": 0,
            "task_state": 2, "interp_state": 0}"#;

        let state = RobotState::state_from_str(json);

        // 6 维关节要能装进 [f64; 9]，后面 3 位补 0
        assert!((state.joint_actual_position[0] - 270.0802).abs() < 1e-6);
        assert!((state.joint_actual_position[5] - 22.62322).abs() < 1e-6);
        assert_eq!(state.joint_actual_position[6], 0.0);
        assert!((state.actual_position[2] - 379.94114678648674).abs() < 1e-9);
        // "0x0" 必须归一化成 "0"，否则 state_alarm 会恒报报警
        assert_eq!(state.error_code, "0");
        assert!(!state.enabled[0]);
        assert!(state.rapidrate[0]);
        assert!(!state.protective_stop[0]);
        assert!(matches!(state.task_state, TaskState::PowerOn));
        assert!(matches!(state.interp_mode, InterpState::Idle));

        // 上电提示码 0x983099 属于信息段，必须归一化成 "0"，
        // 否则 `state_alarm` 会把它当报警，上电后所有轨迹都会被拦住。
        let info = r#"{"errcode": "0x983099", "errmsg": "[983099] The robot has been powered on ."}"#;
        assert_eq!(RobotState::state_from_str(info).error_code, "0");
        // 真错误码要原样保留（0x8 = 急停类，协议 13 个错误码之一）
        let err = r#"{"errcode": "0x8"}"#;
        assert_eq!(RobotState::state_from_str(err).error_code, "8");
    }
}
