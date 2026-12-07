//! 底层命令层：`RobotImpl` 上一个方法对应一条 JAKA TCP/JSON 指令。
//!
//! 绝大多数方法由 `cmd_fn!` 批量生成，固定是"构造请求 → `NetWork::send_and_recv`
//! → 取 `Response::state`"。每个方法返回 `RobotResult<XxxState>`：链路错误、空回执、
//! 反序列化失败是 `Err`；控制器层面的拒绝体现在 `XxxState::error_code` 里，
//! 多数 `XxxState` 是 `DefaultState` 的别名，`errorCode != "0"` 转 `RobotResult<()>`
//! 即为 `Err`（见 `types::robot_type` 的 `From` 实现）。
//!
//! 伺服三条（`_servo_j_nowait` / `_servo_j_poll` / `_servo_j_drain`）单独手写：
//! 它们不能走同步往返，要和 `NetWork` 的帧队列配合，才能保证"发一帧不回等"。

use crate::{network::NetWork, types::*};
use robot_behavior::RobotResult;
use serde::{Deserialize, Serialize};

#[derive(Default, Clone)]
pub struct RobotImpl<const N: usize> {
    network: NetWork,
}

macro_rules! cmd_fn {
    ($fn_name:ident, $command:expr; $arg_name:ident: $arg_type:ty; $ret_type:ty) => {
        pub fn $fn_name(&mut self, arg: $arg_type) -> RobotResult<$ret_type> {
            let response: Response<$command, $ret_type> =
                self.network
                    .send_and_recv(Request::<$command, $arg_type>::from(arg))?;
            Ok(response.state)
        }
    };
    ($fn_name:ident, $command:expr;; $ret_type:ty) => {
        pub fn $fn_name(&mut self) -> RobotResult<$ret_type> {
            let response: Response<$command, $ret_type> =
                self.network
                    .send_and_recv(Request::<$command, ()>::from(()))?;
            Ok(response.state)
        }
    };
}

impl<const N: usize> RobotImpl<N> {
    #[cfg(test)]
    pub(crate) fn from_test_stream(stream: std::net::TcpStream) -> Self {
        Self { network: NetWork::from_test_stream(stream) }
    }

    pub fn new(ip: &str) -> Self {
        RobotImpl { network: NetWork::new(ip) }
    }
}

impl<const N: usize> RobotImpl<N>
where
    [f64; N]: Serialize + for<'a> Deserialize<'a>,
{
    cmd_fn!(_power_on, {Command::PowerOn};; PowerOnState);
    cmd_fn!(_power_off, {Command::PowerOff};; PowerOffState);
    cmd_fn!(_enable, {Command::EnableRobot};; EnableRobotState);
    cmd_fn!(_joint_move, {Command::JointMove}; data: JointMoveData::<N>; JointMoveState);
    cmd_fn!(_end_move, {Command::EndMove};data: EndMoveData::<N>; EndMoveState);
    cmd_fn!(_shutdown, {Command::Shutdown};; ShutdownState);
    cmd_fn!(_quit, {Command::Quit};; QuitState);
    cmd_fn!(_get_robot_state, {Command::GetRobotState};; GetRobotStateState);
    cmd_fn!(_disable, {Command::DisableRobot};; DisableRobotState);
    cmd_fn!(_torque_control_enable, {Command::TorqueControlEnable};; TorqueControlEnableState);
    cmd_fn!(_torque_feedforward, {Command::TorqueFeedforward}; data: TorqueFeedforwardData; TorqueFeedforwardState);
    cmd_fn!(_servo_move, {Command::ServoMove}; data: ServoMoveData; ServoMoveState);
    // 伺服状态查询与工具坐标系查询：`servo_move` 返回成功不代表控制器真的进了伺服模式
    // （协议 §8.1）；程序内部 FK 一律法兰口径，执行前要确认控制器没有残留非 0 的工具坐标系。
    cmd_fn!(_is_in_servomove, {Command::IsInServomove};; IsInServomoveState);
    cmd_fn!(_get_curr_tool_id, {Command::GetCurrToolId};; GetCurrToolIdState);
    cmd_fn!(_servo_j, {Command::ServoJ}; data: ServoJData::<N>; ServoJState);
    cmd_fn!(_servo_p, {Command::ServoP}; data: ServoPData; ServoPState);

    /// 伺服帧只发不收（底层见 `NetWork::send_only`）。
    ///
    /// 用途：`servo_j` 的 RTT 中位 7.2ms、下发周期 8ms，同步等回执只剩 0.8ms 余量；
    /// 只发不收让发送路径完全不等往返，回执留到下一帧帧首再取。
    pub fn _servo_j_nowait(&mut self, data: ServoJData<N>) -> RobotResult<()> {
        self.network
            .send_only(Request::<{ Command::ServoJ }, ServoJData<N>>::from(data))
    }

    /// 取一条已到达的 `servo_j` 回执（最多等 `budget`）。
    ///
    /// `None` = 此刻没有回执（正常）；`Some(Err(..))` = 链路或解析错误。
    pub fn _servo_j_poll(
        &mut self,
        budget: std::time::Duration,
    ) -> Option<RobotResult<ServoJState>> {
        self.network
            .try_recv::<Response<{ Command::ServoJ }, ServoJState>>(budget)
            .map(|result| result.map(|response| response.state))
    }

    /// 排空未取的 `servo_j` 回执，返回实际消费条数。
    ///
    /// ⚠️ 伺服会话结束前必须调用：残留回执会被后续命令读走，造成整条流错位。
    ///
    /// 参数语义是"至少取 `min_frames` 条 + 一个时间窗"，由 `NetWork::drain_frames`
    /// 以"取空"为准循环（详见该函数注释）。只按 `min_frames` 取是不够的：
    /// 它只是本地记账的期望条数，控制器真实回执数可能更多（退出时刻恰有一帧在途），
    /// 漏掉残留回执就是实机 `missing field len` 的成因。
    pub fn _servo_j_drain(&mut self, min_frames: usize, window: std::time::Duration) -> usize {
        self.network
            .drain_frames::<Response<{ Command::ServoJ }, ServoJState>>(min_frames, window)
    }
    cmd_fn!(_get_data, {Command::GetData};; GetDataState);
    cmd_fn!(_rapid_rate, {Command::RapidRate}; data: RapidRateData; RapidRateState);
    cmd_fn!(_load_program, {Command::LoadProgram}; data: LoadProgramData; LoadProgramState);
    cmd_fn!(_get_loaded_program, {Command::GetLoadedProgram};; GetLoadedProgramState);
    cmd_fn!(_play_program, {Command::PlayProgram};; PlayProgramState);
    cmd_fn!(_pause_program, {Command::PauseProgram};; PauseProgramState);
    cmd_fn!(_resume_program, {Command::ResumeProgram};; ResumeProgramState);
    cmd_fn!(_stop_program, {Command::StopProgram};; StopProgramState);
    cmd_fn!(_get_program_state, {Command::GetProgramState};; GetProgramStateState);
    cmd_fn!(_set_digital_output, {Command::SetDigitalOutput}; data: SetDigitalOutputData; SetDigitalOutputState);
    cmd_fn!(_get_digital_input_status, {Command::GetDigitalInputStatus};; GetDigitalInputStatusState);
    cmd_fn!(_set_analog_output, {Command::SetAnalogOutput}; data: SetAnalogOutputData; SetAnalogOutputState);
    cmd_fn!(_set_tool_offsets, {Command::SetToolOffsets}; data: SetToolOffsetsData; SetToolOffsetsState);
    cmd_fn!(_set_tool_id, {Command::SetToolId}; data: SetToolIdData; SetToolIdState);
    cmd_fn!(_set_user_offsets, {Command::SetUserOffsets}; data: SetUserOffsetsData; SetUserOffsetsState);
    cmd_fn!(_set_user_id, {Command::SetUserId}; data: SetUserIdData; SetUserIdState);
    cmd_fn!(_get_extio_status, {Command::GetExtioStatus};; GetExtioStatusState);
    cmd_fn!(_get_funcdi_status, {Command::GetFuncdiStatus};; GetFuncdiStatusState);
    cmd_fn!(_drag_status, {Command::DragStatus};; DragStatusState);
    cmd_fn!(_query_user_defined_variable, {Command::QueryUserDefinedVariable};; QueryUserDefinedVariableState);
    cmd_fn!(_modify_user_defined_variable, {Command::ModifyUserDefinedVariable}; data: ModifyUserDefinedVariableData; ModifyUserDefinedVariableState);
    cmd_fn!(_protective_stop_status, {Command::ProtectiveStopStatus};; ProtectiveStopStatusState);
    cmd_fn!(_jog, {Command::Jog}; data: JogData; JogState);
    cmd_fn!(_move_l, {Command::MoveL}; data: MoveLData; MoveLState);
    cmd_fn!(_wait_complete, {Command::WaitComplete};; WaitCompleteState);
    cmd_fn!(_set_payload, {Command::SetPayload}; data: SetPayloadData; SetPayloadState);
    cmd_fn!(_get_payload, {Command::GetPayload};; GetPayloadState);
    cmd_fn!(_set_clsn_sensitivity, {Command::SetClsnSensitivity}; data: SetClsnSensitivityData; SetClsnSensitivityState);
    cmd_fn!(_get_clsn_sensitivity, {Command::GetClsnSensitivity};; GetClsnSensitivityState);
    // 查询控制器运动队列状态（方案 3 背压判据用）
    cmd_fn!(_get_motion_state, {Command::GetMotionState};; GetMotionStateState);
    // 临时开关 10000 端口推送字段
    cmd_fn!(_set_optional_info_config, {Command::SetOptionalInfoConfig}; data: SetOptionalInfoConfigData; SetOptionalInfoConfigState);
    cmd_fn!(_set_servo_move_filter, {Command::SetServoMoveFilter}; data: SetServoMoveFilterData; SetServoMoveFilterState);
    cmd_fn!(_kine_forward, {Command::KineForward}; data: KineForwardData; KineForwardState);
    cmd_fn!(_kine_inverse, {Command::KineInverse}; data: KineInverseData; KineInverseState);
    cmd_fn!(_clear_error, {Command::ClearError};; ClearErrorState);
    cmd_fn!(_get_joint_pos, {Command::GetJointPos};; GetJointPosState);
    cmd_fn!(_get_tcp_pos, {Command::GetTcpPos};; GetTcpPosState);
    cmd_fn!(_set_tio_vout_param, {Command::SetTioVoutParam}; data: SetTioVoutParamData; SetTioVoutParamState);
    cmd_fn!(_get_tio_vout_param, {Command::GetTioVoutParam};; GetTioVoutParamState);
}
