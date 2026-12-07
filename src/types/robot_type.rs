use std::marker::ConstParamTy;

use robot_behavior::{
    ArmState, JointSample, Pose, RobotException, RobotResult, SpatialSample, StateView,
};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_json::Value;
use serde_with::serde_as;

pub trait CommandSerde: Sized {
    /// 序列化后自动带上 `cmdName`（取自常量泛型 `C`）。
    fn serialize(&self) -> String;
    /// 解析失败返回 `RobotException::DeserializeError`，不 panic。
    fn deserialize(data: &str) -> RobotResult<Self>;
}

/// 全部 JAKA 命令的名字表。
///
/// 每个变体对应协议里的一条命令，`Request<{ Command::X }, D>` / `Response<{ Command::X }, S>`
/// 的常量泛型参数就是它；`CommandSerde` 序列化时把 `#[serde(rename)]` 的名字写进 `cmdName`，
/// 反序列化时再摘掉，所以命令名只需要在这里维护一份。
#[derive(ConstParamTy, PartialEq, Eq, Serialize, Deserialize, Debug)]
pub enum Command {
    #[serde(rename = "power_on")]
    PowerOn,
    #[serde(rename = "power_off")]
    PowerOff,
    #[serde(rename = "enable_robot")]
    EnableRobot,
    #[serde(rename = "joint_move")]
    JointMove,
    #[serde(rename = "end_move")]
    EndMove,
    #[serde(rename = "shutdown")]
    Shutdown,
    #[serde(rename = "quit")]
    Quit,
    #[serde(rename = "get_robot_state")]
    GetRobotState,
    #[serde(rename = "disable_robot")]
    DisableRobot,
    #[serde(rename = "torque_control_enable")]
    TorqueControlEnable,
    #[serde(rename = "torque_feedforward")]
    TorqueFeedforward,
    #[serde(rename = "servo_move")]
    ServoMove,
    /// 查询控制器是否处于 servo 模式（协议 §8.1）。
    /// 用来治"`servo_move` 返回成功、机器人却不动"这类静默失效。
    #[serde(rename = "is_in_servomove")]
    IsInServomove,
    /// 查询当前工具坐标系编号（只读）。
    /// 程序内部 FK 是**法兰口径**，控制器若残留工具坐标系会造成双基准。
    #[serde(rename = "get_curr_tool_id")]
    GetCurrToolId,
    #[serde(rename = "servo_j")]
    ServoJ,
    #[serde(rename = "servo_p")]
    ServoP,
    /// 伺服模式滤波器（协议 §8.5）。
    /// 必须在**退出 servo 模式后**设置；无查询接口，设置即生效、不持久化。
    #[serde(rename = "set_servo_move_filter")]
    SetServoMoveFilter,
    #[serde(rename = "get_data")]
    GetData,
    #[serde(rename = "rapid_rate")]
    RapidRate,
    #[serde(rename = "load_program")]
    LoadProgram,
    #[serde(rename = "get_loaded_program")]
    GetLoadedProgram,
    #[serde(rename = "play_program")]
    PlayProgram,
    #[serde(rename = "pause_program")]
    PauseProgram,
    #[serde(rename = "resume_program")]
    ResumeProgram,
    #[serde(rename = "stop_program")]
    StopProgram,
    #[serde(rename = "get_program_state")]
    GetProgramState,
    #[serde(rename = "set_digital_output")]
    SetDigitalOutput,
    #[serde(rename = "get_digital_input_status")]
    GetDigitalInputStatus,
    #[serde(rename = "set_analog_output")]
    SetAnalogOutput,
    #[serde(rename = "set_tool_offsets")]
    SetToolOffsets,
    #[serde(rename = "set_tool_id")]
    SetToolId,
    #[serde(rename = "set_user_offsets")]
    SetUserOffsets,
    #[serde(rename = "set_user_id")]
    SetUserId,
    #[serde(rename = "get_extio_status")]
    GetExtioStatus,
    #[serde(rename = "get_funcdi_status")]
    GetFuncdiStatus,
    #[serde(rename = "drag_status")]
    DragStatus,
    #[serde(rename = "query_user_defined_variable")]
    QueryUserDefinedVariable,
    #[serde(rename = "modify_user_defined_variable")]
    ModifyUserDefinedVariable,
    #[serde(rename = "protective_stop_status")]
    ProtectiveStopStatus,
    #[serde(rename = "jog")]
    Jog,
    #[serde(rename = "moveL")]
    MoveL,
    #[serde(rename = "wait_complete")] //DEPRECATED
    WaitComplete, //DEPRECATED
    #[serde(rename = "set_payload")]
    SetPayload,
    #[serde(rename = "get_payload")]
    GetPayload,
    #[serde(rename = "set_clsn_sensitivity")]
    SetClsnSensitivity,
    #[serde(rename = "get_clsn_sensitivity")]
    GetClsnSensitivity,
    /// 查询控制器运动队列状态（协议 §7.6）。
    #[serde(rename = "get_motion_state")]
    GetMotionState,
    /// 临时开关 10000 端口的推送字段（协议 §3.2.3）。
    #[serde(rename = "setOptionalInfoConfig")]
    SetOptionalInfoConfig,
    #[serde(rename = "kine_forward")]
    KineForward,
    #[serde(rename = "kine_inverse")]
    KineInverse,
    #[serde(rename = "clear_error")]
    ClearError,
    #[serde(rename = "get_joint_pos")]
    GetJointPos,
    #[serde(rename = "get_tcp_pos")]
    GetTcpPos,
    #[serde(rename = "set_tio_vout_param")]
    SetTioVoutParam,
    #[serde(rename = "get_tio_vout_param")]
    GetTioVoutParam,
}

/// 一条命令的请求体：`D` 是各命令自己的参数结构，无参数时是 `()`。
pub struct Request<const C: Command, D> {
    pub data: D,
}

/// 一条命令的回执体：`S` 是各命令自己的回执结构。
pub struct Response<const C: Command, S> {
    pub state: S,
}

pub enum ErrorCode {
    Success,
    Exception,
    Error,
}

#[derive(Serialize, Deserialize)]
pub struct DefaultState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    /// 回执归属：控制器对每条命令回的 `cmdName`。
    ///
    /// 为什么需要它：`DefaultState` 只认 `errorCode/errorMsg`，对**任何** JSON 都能解析成功，
    /// 于是"上一条命令的迟到回执"（甚至一包 6.9KB 的全量状态）会被安静地当成自己的回执，
    /// 把真正的回执顶给下一条命令，整条流从此错位（实机表现为 `missing field len`）。
    ///
    /// 归属校验在 `NetWork::send_and_recv` 里按**原始 JSON** 做（泛型 `S` 不一定是本类型），
    /// 这里保留字段是为了让上层能看到"这条回执到底是回给谁的"。
    /// 控制器对不支持的命令会回 `{"errorCode":"1","errorMsg":"..."}`（**没有** cmdName），
    /// 所以它必须是 `Option`，不能设成必填。
    #[serde(rename = "cmdName", default, skip_serializing_if = "Option::is_none")]
    pub cmd_name: Option<String>,
}

// power on
pub type PowerOnRequest = Request<{ Command::PowerOn }, ()>;
pub type PowerOnResponse = Response<{ Command::PowerOn }, PowerOnState>;
pub type PowerOnState = DefaultState;

// power off
pub type PowerOffRequest = Request<{ Command::PowerOff }, ()>;
pub type PowerOffResponse = Response<{ Command::PowerOff }, PowerOffState>;
pub type PowerOffState = DefaultState;

// enable robot
pub type EnableRobotRequest = Request<{ Command::EnableRobot }, ()>;
pub type EnableRobotResponse = Response<{ Command::EnableRobot }, EnableRobotState>;
pub type EnableRobotState = DefaultState;

// joint move
pub type JointMoveRequest<const N: usize> = Request<{ Command::JointMove }, JointMoveData<N>>;
pub type JointMoveResponse = Response<{ Command::JointMove }, JointMoveState>;
pub type JointMoveState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct JointMoveData<const N: usize>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    #[serde(rename = "jointPosition")]
    pub joint_position: [f64; N],
    pub speed: f64,
    pub accel: f64,
    #[serde(rename = "relFlag")]
    pub relflag: u8,
}

// end move
pub type EndMoveRequest<const N: usize> = Request<{ Command::EndMove }, EndMoveData<N>>;
pub type EndMoveResponse = Response<{ Command::EndMove }, EndMoveState>;
pub type EndMoveState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct EndMoveData<const N: usize>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    #[serde(rename = "endPosition")]
    pub end_position: [f64; N],
    pub speed: f64,
    pub accel: f64,
}

// shutdown
pub type ShutdownRequest = Request<{ Command::Shutdown }, ()>;
pub type ShutdownResponse = Response<{ Command::Shutdown }, ShutdownState>;
pub type ShutdownState = DefaultState;

// quit
pub type QuitRequest = Request<{ Command::Quit }, ()>;
pub type QuitResponse = Response<{ Command::Quit }, QuitState>;
pub type QuitState = DefaultState;

// get robot state
pub type GetRobotStateRequest = Request<{ Command::GetRobotState }, ()>;
pub type GetRobotStateResponse = Response<{ Command::GetRobotState }, GetRobotStateState>;
#[derive(Serialize, Deserialize)]
pub struct GetRobotStateState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub enable: String,
    pub power: String,
}

// disable robot
pub type DisableRobotRequest = Request<{ Command::DisableRobot }, ()>;
pub type DisableRobotResponse = Response<{ Command::DisableRobot }, DisableRobotState>;
pub type DisableRobotState = DefaultState;

// torque control enable
pub type TorqueControlEnableRequest =
    Request<{ Command::TorqueControlEnable }, TorqueControlEnableData>;
pub type TorqueControlEnableResponse =
    Response<{ Command::TorqueControlEnable }, TorqueControlEnableState>;
pub type TorqueControlEnableState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct TorqueControlEnableData {
    pub enable_flag: u8,
}

// torque feedforward
pub type TorqueFeedforwardRequest = Request<{ Command::TorqueFeedforward }, TorqueFeedforwardData>;
pub type TorqueFeedforwardResponse =
    Response<{ Command::TorqueFeedforward }, TorqueFeedforwardState>;
pub type TorqueFeedforwardState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct TorqueFeedforwardData {
    #[serde(rename = "grvCurrent")]
    pub grv_current: [f64; 6],
    #[serde(rename = "includeGrvFlag")]
    pub includegrvflag: u8,
}

// servo move
pub type ServoMoveRequest = Request<{ Command::ServoMove }, ServoMoveData>;
pub type ServoMoveResponse = Response<{ Command::ServoMove }, ServoMoveState>;
pub type ServoMoveState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct ServoMoveData {
    #[serde(rename = "relFlag")]
    pub relflag: u8,
}

// is in servomove
/// 协议 §8.1：回执为 `{"errorCode":"0","errorMsg":"","in_servomove":true}`。
/// 字段用 `default` 兜底：控制器报错时不会带 `in_servomove`。
pub type IsInServomoveRequest = Request<{ Command::IsInServomove }, ()>;
pub type IsInServomoveResponse = Response<{ Command::IsInServomove }, IsInServomoveState>;
#[derive(Serialize, Deserialize)]
pub struct IsInServomoveState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(default)]
    pub in_servomove: bool,
}

// get curr tool id
/// 回执为 `{"errorCode":"0","errorMsg":"","id":0}`；`default` 兜住报错回执（不带 `id`）。
pub type GetCurrToolIdRequest = Request<{ Command::GetCurrToolId }, ()>;
pub type GetCurrToolIdResponse = Response<{ Command::GetCurrToolId }, GetCurrToolIdState>;
#[derive(Serialize, Deserialize)]
pub struct GetCurrToolIdState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(default)]
    pub id: u8,
}

// servo j
pub type ServoJRequest<const N: usize> = Request<{ Command::ServoJ }, ServoJData<N>>;
pub type ServoJResponse = Response<{ Command::ServoJ }, ServoJState>;
/// `servo_j` 回执：在 `DefaultState` 基础上补协议 §8.3 的 `que_num`。
///
/// 为什么不直接用 `DefaultState`：`que_num` 是控制器回的**伺服队列长度**
/// （协议 §8.3："que_num：控制器返回的伺服队列长度"，保留历史字段拼写），
/// 丢掉它就看不出"队列是否在累积/回执是否积压"。
/// 出错时控制器回的是不带 `cmdName`、也不带 `que_num` 的 65B 兜底报文，
/// 所以两者都必须带 `default`，否则解析反而变严格、会误报 `missing field`。
///
/// 注意：本类型只用于 `servo_j` 的回执；`send_and_recv` 的归属校验按原始 JSON 做，
/// 不依赖这里的字段。
#[derive(Serialize, Deserialize)]
pub struct ServoJState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "cmdName", default, skip_serializing_if = "Option::is_none")]
    pub cmd_name: Option<String>,
    /// 控制器回的伺服队列长度；错误回执里没有这个字段 → 按 0 处理。
    #[serde(rename = "que_num", default)]
    pub que_num: i64,
}
#[derive(Serialize, Deserialize)]
pub struct ServoJData<const N: usize>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    #[serde(rename = "jointPosition")]
    pub joint_angles: [f64; N],
    #[serde(rename = "relFlag")]
    pub relflag: u8,
}

// servo p
pub type ServoPRequest = Request<{ Command::ServoP }, ServoPData>;
pub type ServoPResponse = Response<{ Command::ServoP }, ServoPState>;
pub type ServoPState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct ServoPData {
    #[serde(rename = "catPosition")]
    pub cat_position: [f64; 6],
    #[serde(rename = "relFlag")]
    pub relflag: u8,
}

// servo move filter
/// 伺服模式滤波器（协议 §8.5）。
///
/// `filter_type`：0 不滤波 / 1 关节空间一阶低通 / 2 关节非线性 / 3 关节多阶均值 /
/// 4 笛卡尔非线性 / 5 速度前瞻。只有 type=1 需要 `lpf_cf`（截止频率，Hz），
/// 因此用 `Option` + `skip_serializing_if` 保证其它类型不会多带一个字段。
pub type SetServoMoveFilterRequest =
    Request<{ Command::SetServoMoveFilter }, SetServoMoveFilterData>;
pub type SetServoMoveFilterResponse =
    Response<{ Command::SetServoMoveFilter }, SetServoMoveFilterState>;
pub type SetServoMoveFilterState = DefaultState;
#[derive(Serialize, Deserialize, Default)]
pub struct SetServoMoveFilterData {
    #[serde(rename = "filter_type")]
    pub filter_type: u8,
    #[serde(rename = "lpf_cf", skip_serializing_if = "Option::is_none")]
    pub lpf_cf: Option<f64>,
}

// get data
pub type GetDataRequest = Request<{ Command::GetData }, ()>;
pub type GetDataResponse = Response<{ Command::GetData }, GetDataState>;

/// `get_data` 的回执：控制器当前状态的整包快照。
///
/// 口径：`joint_actual_position` 是**度**；`actual_position` 前三位是法兰位置**毫米**、
/// 后三位是欧拉角**度**（`ArmState` 用弧度与米，换算见下面的 `From` 实现）。
/// `len` 是整包字节数，且是回执的第一个字段——`NetWork` 靠它分帧。
#[derive(Serialize, Deserialize)]
pub struct GetDataState {
    pub len: u16,
    pub joint_actual_position: [f64; 6],
    pub drag_status: bool,
    pub actual_position: [f64; 6],
    pub din: Vec<u8>,
    pub dout: Vec<u8>,
    pub ain: Vec<f64>,
    pub aout: Vec<f64>,
    pub tio_din: Vec<u8>,
    pub tio_dout: Vec<u8>,
    pub tio_ain: Vec<f64>,
    pub relay_io: Vec<u8>,
    pub mb_slave_din: Vec<u8>,
    pub mb_slave_dout: Vec<u8>,
    pub mb_slave_ain: Vec<f64>,
    pub mb_slave_aout: Vec<f64>,
    pub pn_dev_din: Vec<u8>,
    pub pn_dev_dout: Vec<u8>,
    pub pn_dev_ain: Vec<f64>,
    pub pn_dev_aout: Vec<f64>,
    pub eip_adpt_din: Vec<u8>,
    pub eip_adpt_dout: Vec<u8>,
    pub eip_adpt_ain: Vec<f64>,
    pub eip_adpt_aout: Vec<f64>,
    pub task_state: u8,
    pub homed: [u8; 9],
    pub task_mode: u8,
    pub interp_state: u8,
    pub enabled: bool,
    pub paused: bool,
    pub rapidrate: f64,
    pub current_tool_id: u8,
    pub current_user_id: u8,
    pub protective_stop: u8,
    pub on_soft_limit: u8,
    pub emergency_stop: u8,
    pub drag_near_limit: [u8; 6],
    pub powered_on: u8,
    pub inpos: bool,
    pub executing_line: u8,
    pub curr_tcp_trans_vel: f64,

    // #[serde(rename = "cmdName")]
    // pub cmd_name: String,
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
}

impl<const N: usize> From<GetDataState> for ArmState<N> {
    fn from(value: GetDataState) -> Self {
        let joint: [f64; N] = value.joint_actual_position[..N].try_into().unwrap();
        let joint = joint.map(|f| f.to_radians());

        let cartesian_tran: [f64; 3] = value.actual_position[0..3].try_into().unwrap();
        let cartesian_tran = cartesian_tran.map(|f| f / 1000.0);
        let cartesian_rot: [f64; 3] = value.actual_position[3..6].try_into().unwrap();
        let cartesian_rot = cartesian_rot.map(|f| f.to_radians());
        let pose_o_to_ee = Pose::Euler(cartesian_tran, cartesian_rot);

        ArmState {
            joint: StateView::from_meas(JointSample {
                q: Some(joint),
                dq: None,
                ddq: None,
                tau: None,
                dtau: None,
            }),
            flange: StateView::from_meas(SpatialSample {
                pose: Some(pose_o_to_ee),
                vel: None,
                acc: None,
                wrench: None,
            }),
            load: None,
            ..Default::default()
        }
    }
}

// rapid rate
pub type RapidRateRequest = Request<{ Command::RapidRate }, RapidRateData>;
pub type RapidRateResponse = Response<{ Command::RapidRate }, RapidRateState>;
pub type RapidRateState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct RapidRateData {
    pub rate_value: f64,
}

// load program
pub type LoadProgramRequest = Request<{ Command::LoadProgram }, LoadProgramData>;
pub type LoadProgramResponse = Response<{ Command::LoadProgram }, LoadProgramState>;
pub type LoadProgramState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct LoadProgramData {
    #[serde(rename = "programName")]
    pub program_name: String,
}

// get loaded program
pub type GetLoadedProgramRequest = Request<{ Command::GetLoadedProgram }, ()>;
pub type GetLoadedProgramResponse = Response<{ Command::GetLoadedProgram }, GetLoadedProgramState>;
#[derive(Serialize, Deserialize)]
pub struct GetLoadedProgramState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "programName")]
    pub program_name: String,
}

// play program
pub type PlayProgramRequest = Request<{ Command::PlayProgram }, ()>;
pub type PlayProgramResponse = Response<{ Command::PlayProgram }, PlayProgramState>;
pub type PlayProgramState = DefaultState;

// pause program
pub type PauseProgramRequest = Request<{ Command::PauseProgram }, ()>;
pub type PauseProgramResponse = Response<{ Command::PauseProgram }, PauseProgramState>;
pub type PauseProgramState = DefaultState;

// resume program
pub type ResumeProgramRequest = Request<{ Command::ResumeProgram }, ()>;
pub type ResumeProgramResponse = Response<{ Command::ResumeProgram }, ResumeProgramState>;
pub type ResumeProgramState = DefaultState;

// stop program
pub type StopProgramRequest = Request<{ Command::StopProgram }, ()>;
pub type StopProgramResponse = Response<{ Command::StopProgram }, StopProgramState>;
pub type StopProgramState = DefaultState;

// get program state
pub type GetProgramStateRequest = Request<{ Command::GetProgramState }, ()>;
pub type GetProgramStateResponse = Response<{ Command::GetProgramState }, GetProgramStateState>;
#[derive(Serialize, Deserialize)]
pub struct GetProgramStateState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "programName")]
    pub program_state: String,
}

// set digital output
pub type SetDigitalOutputRequest = Request<{ Command::SetDigitalOutput }, SetDigitalOutputData>;
pub type SetDigitalOutputResponse = Response<{ Command::SetDigitalOutput }, SetDigitalOutputState>;
pub type SetDigitalOutputState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetDigitalOutputData {
    #[serde(rename = "type")]
    pub type_number: u8,
    pub index: u8,
    pub value: u8,
}

// get digital input status
pub type GetDigitalInputStatusRequest = Request<{ Command::GetDigitalInputStatus }, ()>;
pub type GetDigitalInputStatusResponse =
    Response<{ Command::GetDigitalInputStatus }, GetDigitalInputStatusState>;
#[serde_as]
#[derive(Serialize, Deserialize)]
pub struct GetDigitalInputStatusState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde_as(as = "[_; 64]")]
    pub din_status: [u8; 64],
}

// set analog output
pub type SetAnalogOutputRequest = Request<{ Command::SetAnalogOutput }, SetAnalogOutputData>;
pub type SetAnalogOutputResponse = Response<{ Command::SetAnalogOutput }, SetAnalogOutputState>;
pub type SetAnalogOutputState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetAnalogOutputData {
    #[serde(rename = "type")]
    pub type_number: u8,
    pub index: u8,
    pub value: f64,
}

// set tool offsets
pub type SetToolOffsetsRequest = Request<{ Command::SetToolOffsets }, SetToolOffsetsData>;
pub type SetToolOffsetsResponse = Response<{ Command::SetToolOffsets }, SetToolOffsetsState>;
pub type SetToolOffsetsState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetToolOffsetsData {
    pub tooloffset: [f64; 6],
    pub id: u8,
    pub name: String,
}

// set tool id
pub type SetToolIdRequest = Request<{ Command::SetToolId }, SetToolIdData>;
pub type SetToolIdResponse = Response<{ Command::SetToolId }, SetToolIdState>;
pub type SetToolIdState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetToolIdData {
    pub tool_id: u8,
}

// pub set user offsets
pub type SetUserOffsetsRequest = Request<{ Command::SetUserOffsets }, SetUserOffsetsData>;
pub type SetUserOffsetsResponse = Response<{ Command::SetUserOffsets }, SetUserOffsetsState>;
pub type SetUserOffsetsState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetUserOffsetsData {
    pub useroffset: [f64; 6], // The vendor documentation misspells this variable name.
    pub id: u8,
    pub name: String,
}

// set user id
pub type SetUserIdRequest = Request<{ Command::SetUserId }, SetUserIdData>;
pub type SetUserIdResponse = Response<{ Command::SetUserId }, SetUserIdState>;
pub type SetUserIdState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetUserIdData {
    pub user_frame_id: u8, // The vendor documentation describes this variable name incorrectly.
}

// get extio status
pub type GetExtioStatusRequest = Request<{ Command::GetExtioStatus }, ()>;
pub type GetExtioStatusResponse = Response<{ Command::GetExtioStatus }, GetExtioStatusState>;
#[derive(Serialize, Deserialize)]
pub struct GetExtioStatusState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub extio_status: ExtioStatus,
}
#[derive(Serialize, Deserialize)]
pub struct ExtioStatus {
    pub version: u8,
    pub setups: Vec<Value>,
}
// struct ExtioSetup {
//     setup_id: u8,
//     mobus_io_name: String,
//     address: SocketAddrV4,
//     channel_counts: ChannelCounts,
//     pinmap: HashMap<String, u8>,
// }
// struct ChannelCounts {
//     ai: (u8, u8),
//     do_: (u8, u8),
//     ao: (u8, u8),
//     di: (u8, u8),
// }
// struct ExtioCurrentState {
//     state: u8,
//     di: (u8, u8, u8, u8, u8, u8, u8, u8),
// }

// get funcdi status
pub type GetFuncdiStatusRequest = Request<{ Command::GetFuncdiStatus }, ()>;
pub type GetFuncdiStatusResponse = Response<{ Command::GetFuncdiStatus }, GetFuncdiStatusState>;
#[derive(Serialize, Deserialize)]
pub struct GetFuncdiStatusState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub funcdi_status: [[i8; 2]; 12],
}

// pub drag status
pub type DragStatusRequest = Request<{ Command::DragStatus }, ()>;
pub type DragStatusResponse = Response<{ Command::DragStatus }, DragStatusState>;
#[derive(Serialize, Deserialize)]
pub struct DragStatusState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub drag_status: bool,
}

// query user defined variable
pub type QueryUserDefinedVariableRequest = Request<{ Command::QueryUserDefinedVariable }, ()>;
pub type QueryUserDefinedVariableResponse =
    Response<{ Command::QueryUserDefinedVariable }, QueryUserDefinedVariableState>;
#[derive(Serialize, Deserialize)]
pub struct QueryUserDefinedVariableState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub var_list: Vec<Value>,
}

// modify user defined variable
pub type ModifyUserDefinedVariableRequest =
    Request<{ Command::ModifyUserDefinedVariable }, ModifyUserDefinedVariableData>;
pub type ModifyUserDefinedVariableResponse =
    Response<{ Command::ModifyUserDefinedVariable }, ModifyUserDefinedVariableState>;
pub type ModifyUserDefinedVariableState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct ModifyUserDefinedVariableData {
    pub id_new: u32,
    pub alias_new: String,
    pub value_new: Value,
}

// protective stop status
pub type ProtectiveStopStatusRequest = Request<{ Command::ProtectiveStopStatus }, ()>;
pub type ProtectiveStopStatusResponse =
    Response<{ Command::ProtectiveStopStatus }, ProtectiveStopStatusState>;
#[derive(Serialize, Deserialize)]
pub struct ProtectiveStopStatusState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub protective_stop: u8,
}

// jog
pub type JogRequest = Request<{ Command::Jog }, JogData>;
pub type JogResponse = Response<{ Command::Jog }, JogState>;
pub type JogState = DefaultState;
#[derive(Serialize, Deserialize)]
pub enum JogData {
    Mode0 {
        coord_map: u8,
        jnum: u8,
    },
    Mode1 {
        coord_map: u8,
        jnum: u8,
        jogvel: f64,
    },
    Mode2 {
        coord_map: u8,
        jnum: u8,
        jogvel: f64,
        poscmd: f64,
    },
}

impl JogData {
    pub fn jog_mode(&self) -> u8 {
        match self {
            JogData::Mode0 { .. } => 0,
            JogData::Mode1 { .. } => 1,
            JogData::Mode2 { .. } => 2,
        }
    }
}

// move l
pub type MoveLRequest = Request<{ Command::MoveL }, MoveLData>;
pub type MoveLResponse = Response<{ Command::MoveL }, MoveLState>;
pub type MoveLState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct MoveLData {
    #[serde(rename = "cartPosition")]
    pub cart_position: [f64; 6],
    pub speed: f64,
    pub accel: f64,
    #[serde(rename = "relFlag")]
    pub relflag: u8,
    #[serde(default)]
    pub tol: f64, // 协议的可选字段，缺省 0
    // 原生 JAKA 协议支持 isBlock，默认为 false（非阻塞）
    #[serde(rename = "isBlock", default)]
    pub is_block: bool, 
}

// wait complete DEPRECATED
pub type WaitCompleteRequest = Request<{ Command::WaitComplete }, ()>;
pub type WaitCompleteResponse = Response<{ Command::WaitComplete }, WaitCompleteState>;
pub type WaitCompleteState = DefaultState;

// set payload
pub type SetPayloadRequest = Request<{ Command::SetPayload }, SetPayloadData>;
pub type SetPayloadResponse = Response<{ Command::SetPayload }, SetPayloadState>;
pub type SetPayloadState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetPayloadData {
    pub mass: f64,
    pub centroid: [f64; 3],
}

// get payload
pub type GetPayloadRequest = Request<{ Command::GetPayload }, ()>;
pub type GetPayloadResponse = Response<{ Command::GetPayload }, GetPayloadState>;
#[derive(Serialize, Deserialize)]
pub struct GetPayloadState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub mass: f64,
    pub centroid: [f64; 3],
}

// set clsn sensitivity
pub type SetClsnSensitivityRequest =
    Request<{ Command::SetClsnSensitivity }, SetClsnSensitivityData>;
pub type SetClsnSensitivityResponse =
    Response<{ Command::SetClsnSensitivity }, SetClsnSensitivityState>;
pub type SetClsnSensitivityState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetClsnSensitivityData {
    #[serde(rename = "sensitivityVal")]
    pub sensitivity_level: u8,
}

// get clsn sensitivity
pub type GetClsnSensitivityRequest = Request<{ Command::GetClsnSensitivity }, ()>;
pub type GetClsnSensitivityResponse =
    Response<{ Command::GetClsnSensitivity }, GetClsnSensitivityState>;
#[derive(Serialize, Deserialize)]
pub struct GetClsnSensitivityState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "sensitivityLevel")]
    pub sensitivity_level: u8,
}

// get motion state
/// 控制器运动队列状态，协议 §7.6：
/// `{"cmdName":"get_motion_state"}` → `{"queue":0,"queue_full":false,"active_queue":0,"inpos":true,...}`。
///
/// 方案 3 的背压判据用它——`queue` 是控制器队列里真实积压的段数，
/// 比"目标−实际 关节差"可靠（后者会随积压持续增长，无法自限）。
pub type GetMotionStateRequest = Request<{ Command::GetMotionState }, ()>;
pub type GetMotionStateResponse = Response<{ Command::GetMotionState }, GetMotionStateState>;
#[derive(Serialize, Deserialize)]
pub struct GetMotionStateState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    /// 队列中的指令条数
    #[serde(default)]
    pub queue: i64,
    /// 队列是否已满
    #[serde(default)]
    pub queue_full: bool,
    /// 正在执行的指令条数
    #[serde(default)]
    pub active_queue: i64,
    /// 是否已到位
    #[serde(default)]
    pub inpos: bool,
}

// set optional info config
/// 开关 10000 端口的推送字段，协议 §3.2.3：
/// `{"cmdName":"setOptionalInfoConfig","section":"ATTROPTIONALDATA","key":"din","value":0}`。
///
/// 只用于"轨迹执行/记录期间临时瘦身"，**用完必须恢复 `value=1`**。
pub type SetOptionalInfoConfigRequest =
    Request<{ Command::SetOptionalInfoConfig }, SetOptionalInfoConfigData>;
pub type SetOptionalInfoConfigResponse =
    Response<{ Command::SetOptionalInfoConfig }, SetOptionalInfoConfigState>;
pub type SetOptionalInfoConfigState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetOptionalInfoConfigData {
    pub section: String,
    pub key: String,
    pub value: u8,
}

// kine forward
pub type KineForwardRequest = Request<{ Command::KineForward }, ()>;
pub type KineForwardResponse = Response<{ Command::KineForward }, KineForwardState>;
#[derive(Serialize, Deserialize)]
pub struct KineForwardState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "jointPosition")]
    pub joint_angles: [f64; 6],
}
#[derive(Serialize, Deserialize)]
pub struct KineForwardData {
    #[serde(rename = "cartPosition")]
    pub cart_position: [f64; 6],
}

// kine inverse
pub type KineInverseRequest = Request<{ Command::KineInverse }, KineInverseData>;
pub type KineInverseResponse = Response<{ Command::KineInverse }, KineInverseState>;
#[derive(Serialize, Deserialize)]
pub struct KineInverseState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    #[serde(rename = "cartPosition")]
    pub cart_position: [f64; 6],
}
#[derive(Serialize, Deserialize)]
pub struct KineInverseData {
    #[serde(rename = "jointPosition")]
    pub joint_angles: [f64; 6],
}

// clear error
pub type ClearErrorRequest = Request<{ Command::ClearError }, ()>;
pub type ClearErrorResponse = Response<{ Command::ClearError }, ClearErrorState>;
pub type ClearErrorState = DefaultState;

// get joint pos
pub type GetJointPosRequest = Request<{ Command::GetJointPos }, ()>;
pub type GetJointPosResponse = Response<{ Command::GetJointPos }, GetJointPosState>;
#[derive(Serialize, Deserialize)]
pub struct GetJointPosState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub joint_pos: [f64; 6],
}

// get tcp pos
pub type GetTcpPosRequest = Request<{ Command::GetTcpPos }, ()>;
pub type GetTcpPosResponse = Response<{ Command::GetTcpPos }, GetTcpPosState>;
#[derive(Serialize, Deserialize)]
pub struct GetTcpPosState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub tcp_pos: [f64; 6],
}

// set tio vout param
pub type SetTioVoutParamRequest = Request<{ Command::SetTioVoutParam }, SetTioVoutParamData>;
pub type SetTioVoutParamResponse = Response<{ Command::SetTioVoutParam }, SetTioVoutParamState>;
pub type SetTioVoutParamState = DefaultState;
#[derive(Serialize, Deserialize)]
pub struct SetTioVoutParamData {
    pub tio_vout_ena: u8,
    pub tio_vout_vol: u8,
}

// get tio vout param
pub type GetTioVoutParamRequest = Request<{ Command::GetTioVoutParam }, ()>;
pub type GetTioVoutParamResponse = Response<{ Command::GetTioVoutParam }, GetTioVoutParamState>;
#[derive(Serialize, Deserialize, Debug)]
pub struct GetTioVoutParamState {
    #[serde(rename = "errorCode")]
    pub error_code: String,
    #[serde(rename = "errorMsg")]
    pub error_msg: String,
    pub tio_vout_ena: u8,
    pub tio_vout_vol: u8,
}

#[derive(Debug, Clone, Copy)]
pub enum TioVoutMode {
    V12V,
    V24V,
}

#[derive(Debug, Clone, Copy)]
pub enum TioVout {
    Enable(TioVoutMode),
    Disable,
}

impl From<DefaultState> for RobotResult<()> {
    fn from(state: DefaultState) -> Self {
        if state.error_code == "0" {
            Ok(())
        } else {
            Err(RobotException::CommandException(format!(
                "[{}: {}]",
                state.error_code, state.error_msg
            )))
        }
    }
}

/// `ServoJState` → `RobotResult<()>`：`servo_stream` 里 `_servo_j(...) ?` 之后要的转换。
/// 语义与上面的 `From<DefaultState>` **完全一致**（`errorCode == "0"` 即成功）。
impl From<ServoJState> for RobotResult<()> {
    fn from(state: ServoJState) -> Self {
        if state.error_code == "0" {
            Ok(())
        } else {
            Err(RobotException::CommandException(format!(
                "[{}: {}]",
                state.error_code, state.error_msg
            )))
        }
    }
}

impl<const C: Command, D> From<D> for Request<C, D> {
    fn from(data: D) -> Self {
        Self { data }
    }
}

impl<const C: Command, S> From<S> for Response<C, S> {
    fn from(state: S) -> Self {
        Self { state }
    }
}

impl<const C: Command, S> Response<C, S> {
    pub fn into_state(self) -> S {
        self.state
    }
}

impl<const C: Command, D> CommandSerde for Request<C, D>
where
    D: Serialize + DeserializeOwned,
{
    fn serialize(&self) -> String {
        let mut value = serde_json::to_value(&self.data).unwrap();
        let command = serde_json::to_value(&C).unwrap();
        match &mut value {
            Value::Object(obj) => {
                obj.insert("cmdName".to_string(), command);
            }
            Value::Null => {
                let mut obj = serde_json::Map::new();
                obj.insert("cmdName".to_string(), serde_json::to_value(C).unwrap());
                value = Value::Object(obj);
            }
            _ => {}
        }
        value.to_string()
    }
    fn deserialize(data: &str) -> RobotResult<Self> {
        let mut value: Value = serde_json::from_str(data)
            .map_err(|e| RobotException::DeserializeError(e.to_string()))?;
        if let Value::Object(obj) = &mut value {
            obj.remove("cmdName");
        }
        serde_json::from_value::<D>(value)
            .map(|data| Request { data })
            .map_err(|e| RobotException::DeserializeError(e.to_string()))
    }
}

impl<const C: Command, S> CommandSerde for Response<C, S>
where
    S: Serialize + DeserializeOwned,
{
    fn serialize(&self) -> String {
        let mut value = serde_json::to_value(&self.state).unwrap();
        match &mut value {
            Value::Object(obj) => {
                obj.insert("cmdName".to_string(), serde_json::to_value(C).unwrap());
            }
            Value::Null => {
                let mut obj = serde_json::Map::new();
                obj.insert("cmdName".to_string(), serde_json::to_value(C).unwrap());
                value = Value::Object(obj);
            }
            _ => {}
        }
        value.to_string()
    }
    fn deserialize(data: &str) -> RobotResult<Self> {
        let mut value: Value = serde_json::from_str(data)
            .map_err(|e| RobotException::DeserializeError(e.to_string()))?;
        if let Value::Object(obj) = &mut value {
            obj.remove("cmdName");
        }
        serde_json::from_value::<S>(value)
            .map(|state| Response { state })
            .map_err(|e| RobotException::DeserializeError(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::{CommandSerde, PowerOnResponse, ServoMoveRequest};
    use robot_behavior::RobotException;

    fn assert_deserialize_error<T>(result: Result<T, RobotException>) {
        assert!(matches!(result, Err(RobotException::DeserializeError(_))));
    }

    #[test]
    fn request_rejects_invalid_json_without_panicking() {
        for data in [
            "",
            "not json",
            "{",
            r#"{"cmdName":"servo_move","relFlag":1"#,
        ] {
            assert_deserialize_error(ServoMoveRequest::deserialize(data));
        }
        assert_deserialize_error(ServoMoveRequest::deserialize(
            r#"{"cmdName":"servo_move","relFlag":"invalid"}"#,
        ));
    }

    #[test]
    fn response_rejects_invalid_json_without_panicking() {
        for data in [
            "",
            "not json",
            "{",
            r#"{"cmdName":"power_on","errorCode":"0""#,
        ] {
            assert_deserialize_error(PowerOnResponse::deserialize(data));
        }
        assert_deserialize_error(PowerOnResponse::deserialize(
            r#"{"cmdName":"power_on","errorCode":false,"errorMsg":""}"#,
        ));
    }

    #[test]
    fn request_preserves_valid_payload_and_roundtrip() {
        let request = ServoMoveRequest::deserialize(r#"{"cmdName":"servo_move","relFlag":1}"#)
            .expect("valid request");
        assert_eq!(request.data.relflag, 1);
        let encoded = request.serialize();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&encoded).unwrap(),
            serde_json::json!({"cmdName": "servo_move", "relFlag": 1}),
        );
        assert_eq!(
            ServoMoveRequest::deserialize(&encoded)
                .unwrap()
                .data
                .relflag,
            1
        );
    }

    #[test]
    fn response_preserves_valid_payload_and_roundtrip() {
        let response = PowerOnResponse::deserialize(
            r#"{"cmdName":"power_on","errorCode":"0","errorMsg":"ok"}"#,
        )
        .expect("valid response");
        assert_eq!(response.state.error_code, "0");
        assert_eq!(response.state.error_msg, "ok");
        let encoded = response.serialize();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&encoded).unwrap(),
            serde_json::json!({"cmdName": "power_on", "errorCode": "0", "errorMsg": "ok"}),
        );
        let decoded = PowerOnResponse::deserialize(&encoded).unwrap();
        assert_eq!(decoded.state.error_code, "0");
        assert_eq!(decoded.state.error_msg, "ok");
    }
}
