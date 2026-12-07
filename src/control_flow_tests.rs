//! 用回环 JSON 控制器验证真实伺服循环的帧序与错误处理。
//!
//! 每个用例起一个本地 TCP 服务端（mock 控制器），按 `steps` 里声明的顺序核对客户端
//! 实际发出的 `cmdName`，再回一条构造好的回执。帧序断言就是这些测试的主要目的：
//! 一旦驱动层多发/少发/错序，`read_request` 的 `cmdName` 断言会直接失败。
use super::*;
use serde_json::{Value, json};
use std::{
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    // `super` 里没有导出 `thread`，测试自己的 `thread::spawn` 要在这里导入
    thread,
};

/// `get_data` 的回执模板：字段齐全，数值取便于断言的口径
/// （关节 1..6 度、TCP 位置 100/200/300 mm、姿态 0）。
fn get_data() -> Value {
    let mut state = json!({
        "cmdName": "get_data", "errorCode": "0", "errorMsg": "",
        "joint_actual_position": [1.,2.,3.,4.,5.,6.],
        "actual_position": [100.,200.,300.,0.,0.,0.],
        "homed": [0,0,0,0,0,0,0,0,0], "drag_near_limit": [0,0,0,0,0,0],
        "drag_status": false, "enabled": true, "paused": false, "inpos": true,
        "rapidrate": 1., "curr_tcp_trans_vel": 0.
    });
    for name in [
        "len",
        "task_state",
        "task_mode",
        "interp_state",
        "current_tool_id",
        "current_user_id",
        "protective_stop",
        "on_soft_limit",
        "emergency_stop",
        "powered_on",
        "executing_line",
    ] {
        state[name] = json!(0);
    }
    for name in [
        "din",
        "dout",
        "ain",
        "aout",
        "tio_din",
        "tio_dout",
        "tio_ain",
        "relay_io",
        "mb_slave_din",
        "mb_slave_dout",
        "mb_slave_ain",
        "mb_slave_aout",
        "pn_dev_din",
        "pn_dev_dout",
        "pn_dev_ain",
        "pn_dev_aout",
        "eip_adpt_din",
        "eip_adpt_dout",
        "eip_adpt_ain",
        "eip_adpt_aout",
    ] {
        state[name] = json!([]);
    }
    state
}

/// 按行读取一条完整报文。
///
/// 必须按 `'\n'` 切帧，不能"逐字节累积 + 一解析成功就返回"：JSON 在 `}` 处就解析成功了，
/// **尾部的 `'\n'` 会残留在内核缓冲区里**，于是下一条报文读到的是 `"\n..."`，整个流从此错位。
/// 按 `'\n'` 切帧与客户端发出的 `报文 + '\n'` 一致。
fn read_request(stream: &mut TcpStream) -> Value {
    let mut line = Vec::new();
    loop {
        let mut byte = [0];
        stream
            .read_exact(&mut byte)
            .unwrap_or_else(|error| panic!("server read failed: {error}"));
        if byte[0] == b'\n' {
            break;
        }
        if byte[0] != b'\r' {
            line.push(byte[0]);
        }
    }
    serde_json::from_slice(&line).unwrap_or_else(|error| {
        panic!("malformed request {:?}: {error}", String::from_utf8_lossy(&line))
    })
}

/// 起一个 mock 控制器并造一台接到它的机器人。
///
/// `steps` 是 (期望的 `cmdName`, 要回的原始字节) 序列，服务端按顺序核对后回执；
/// 返回的服务线程 join 出来就是客户端真实发出的请求列表，供帧序断言使用。
fn fixture(
    steps: Vec<(&'static str, Vec<u8>)>,
) -> (JakaRobot<(), 6>, thread::JoinHandle<Vec<Value>>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    // 真机连接也开了 `set_nodelay(true)`（见 `NetWork::new`），
    // 测试端保持一致，避免回环上出现 Nagle/延迟 ACK 的假故障
    client.set_nodelay(true).unwrap();
    let server = thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream.set_nodelay(true).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        let mut requests = Vec::new();
        for (command, response) in steps {
            let request = read_request(&mut stream);
            assert_eq!(request["cmdName"], command);
            requests.push(request);
            stream.write_all(&response).unwrap();
            stream.flush().unwrap();
        }
        requests
    });
    let robot = JakaRobot {
        marker: PhantomData,
        robot_impl: RobotImpl::from_test_stream(client),
        robot_state: Arc::new(RwLock::new(RobotState::default())),
        before_observers: control_observers(),
        after_observers: control_observers(),
        is_moving: false,
        // 测试里不需要采样接收器
        sample_sink: None,
        // 测试里直接走轮询，不调 wait_complete
        wait_complete_unsupported: true,
        // 伺服透传参数，取默认值
        servo: ServoConfig::default(),
        coord: OverrideOnce::new(Coord::OCS),
        max_vel: OverrideOnce::new([1.; 6]),
        max_acc: OverrideOnce::new([1.; 6]),
        max_cartesian_vel: OverrideOnce::new(1.),
        max_cartesian_acc: OverrideOnce::new(1.),
        max_rotation_vel: OverrideOnce::new(1.),
        max_rotation_acc: OverrideOnce::new(1.),
    };
    (robot, server)
}

/// 给回执补上行尾 `'\n'`。
///
/// 坏报文（如 `not-a-json`）只能靠"完整一行"被 `take_frame` 交回上层；
/// 没有换行时会一直等到读超时，拿到的是 `NetworkError` 而不是期望的 `DeserializeError`。
fn line(mut body: Vec<u8>) -> Vec<u8> {
    body.push(b'\n');
    body
}
fn ok() -> Vec<u8> {
    line(br#"{"errorCode":"0","errorMsg":""}"#.to_vec())
}
/// `is_in_servomove` 的回执（进/退伺服各查一次）。
fn in_servo(flag: bool) -> Vec<u8> {
    line(
        format!(r#"{{"errorCode":"0","errorMsg":"","in_servomove":{flag}}}"#).into_bytes(),
    )
}
fn state() -> Vec<u8> {
    line(serde_json::to_vec(&get_data()).unwrap())
}

/// 关节版伺服会话的帧序：进入 → 进伺服探测 → 退出 → 退伺服探测（`Break` 不下发 `servo_j`）。
///
/// 关节版 `control_with_flow` **完全开环**（循环内不读任何 TCP），所以这里没有状态帧。
fn joint_break_steps() -> Vec<(&'static str, Vec<u8>)> {
    // 进入/退出各有一条 `is_in_servomove` 探测
    vec![
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(true)),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
    ]
}

/// 笛卡尔版伺服会话的帧序：进入前读一次完整状态 → 进入 → 进伺服探测 → 退出 → 退伺服探测。
///
/// 笛卡尔版 `control_with_flow` 也是开环的，但它会在 `servo_session` **之前**用 `_get_data()`
/// 读一次 `boot_state` 交给闭包（`robot.rs` 里 `let boot_state = self.robot_impl._get_data()?.into();`），
/// 这是循环外唯一一次 TCP 状态读取。所以这条路径的第一帧是 `get_data`，后面才是进入/退出。
fn cartesian_break_steps() -> Vec<(&'static str, Vec<u8>)> {
    // 进入/退出各有一条 `is_in_servomove` 探测
    vec![
        ("get_data", state()),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(true)),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
    ]
}
fn assert_exit(requests: &[Value]) {
    // 笛卡尔入口在会话前还会发一条 `get_data`，首/尾请求不一定就是 `servo_move`，
    // 所以这里只挑 `servo_move` 帧，断言"进入在前、退出在后"；其余帧（如 `get_data`、
    // `servo_j`、`is_in_servomove`）不参与。
    let moves: Vec<&Value> = requests
        .iter()
        .filter(|request| request["cmdName"] == "servo_move")
        .collect();
    assert!(
        moves.len() >= 2,
        "至少应有进入/退出两条 servo_move: {requests:?}"
    );
    assert_eq!(moves.first().unwrap()["relFlag"], 1);
    assert_eq!(moves.last().unwrap()["relFlag"], 0);
}

#[test]
fn joint_break_skips_servo_j_and_exits_session() {
    // 关节版开环后，`Break` 既不读状态也不下发 `servo_j`：
    // 会话里只应有"进入伺服 + 进伺服探测 + 退出伺服 + 退伺服探测"四帧。
    let (mut robot, server) = fixture(joint_break_steps());
    let mut calls = 0;
    <_ as ControlWith<JointPositionControl<6>>>::control_with_flow(&mut robot, |_, _| {
        calls += 1;
        ControlFlow::Break(())
    })
    .unwrap();
    assert_eq!(calls, 1);
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 4);
    // 显式断言"没有任何 `servo_j`"（`Break` 的语义就是本周期不下发命令）
    assert!(
        requests
            .iter()
            .all(|request| request["cmdName"] != "servo_j"),
        "Break 之后不应下发 servo_j: {requests:?}"
    );
    assert_exit(&requests);
}

#[test]
fn cartesian_async_break_skips_servo_p_and_exits_session() {
    // 笛卡尔版 `control_with_flow` 会在进入伺服前用 `_get_data()` 读一次 `boot_state`，
    // 所以帧序是 `get_data → servo_move(1) → is_in_servomove(true) → servo_move(0)
    // → is_in_servomove(false)`。
    let (mut robot, server) = fixture(cartesian_break_steps());
    let mut calls = 0;
    <_ as ControlWith<CartesianPoseControl<6>>>::control_with_flow_async(
        &mut robot,
        async |_, _| {
            calls += 1;
            ControlFlow::Break(())
        },
    )
    .unwrap();
    assert_eq!(calls, 1);
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 5);
    assert_exit(&requests);
}

#[test]
fn legacy_done_sends_final_joint_command_before_exit() {
    // 关节版开环后的帧序：进入 `servo_move(relFlag=1)` → 进伺服探测
    // → 第一帧 `servo_j`（`Continue((q, true))` 的语义是"先下发再退出"）
    // → `servo_move(relFlag=0)` → 退伺服探测。
    let (mut robot, server) = fixture(vec![
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(true)),
        ("servo_j", ok()),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
    ]);
    <_ as ControlWith<JointPositionControl<6>>>::control_with(&mut robot, |_, _| ([0.1; 6], true))
        .unwrap();
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 5);
    // 命令确实是"最后一个目标"并且已经转成 JAKA 的角度单位。
    // `servo_j` 在进入与进伺服探测之后，所以下标是 2。
    let joint = &requests[2];
    assert_eq!(joint["cmdName"], "servo_j");
    let expected_deg = 0.1_f64.to_degrees();
    let positions = &joint["jointPosition"];
    for value in positions.as_array().unwrap() {
        assert!(
            (value.as_f64().unwrap() - expected_deg).abs() < 1e-9,
            "jointPosition 应为 0.1rad 对应的角度: {joint:?}"
        );
    }
    assert_exit(&requests);
}

#[test]
fn malformed_state_and_failed_cleanup_preserve_both_errors() {
    // 关节版是开环的，循环内不读 `get_data`，所以 primary 错误必须来自循环内唯一
    // 一次真正的 TCP 往返：第一帧 `servo_j` 的回执是"合法 UTF-8 + 非法 JSON"，
    // `CommandSerde::deserialize` 会报 `DeserializeError`；
    // 随后 `servo_session` 无条件下发 `servo_move(relFlag=0)`，回执带 `errorCode=42`，
    // 两者都应被保留（`ControlSession { primary, cleanup }`）。
    //
    // 注意 mock 的回执仍要带行尾 `'\n'`：`take_frame` 的第三条判据靠"完整一行"把坏报文
    // 交回上层，没有换行时会一直等到读超时，拿到的是 `NetworkError` 而不是 `DeserializeError`。
    let (mut robot, server) = fixture(vec![
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(true)),
        ("servo_j", line(b"not-a-json".to_vec())),
        (
            "servo_move",
            line(br#"{"errorCode":"42","errorMsg":"exit rejected"}"#.to_vec()),
        ),
        ("is_in_servomove", in_servo(false)),
    ]);
    let mut calls = 0;
    let result =
        <_ as ControlWith<JointPositionControl<6>>>::control_with_flow(&mut robot, |_, _| {
            calls += 1;
            // 闭包本身正常；错误来自 `servo_j` 的回执解析
            ControlFlow::Continue(([0.1; 6], false))
        });
    let Err(RobotException::ControlSession { primary, cleanup }) = result else {
        panic!("expected both failures");
    };
    assert_eq!(calls, 1, "servo_j 报错后不应再进入下一周期");
    assert!(matches!(*primary, RobotException::DeserializeError(_)));
    assert!(cleanup.to_string().contains("exit rejected"));
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 5);
    assert_exit(&requests);
}

/// `servo_move(relFlag:1)` 返回 `errorCode=0`、但控制器报
/// `in_servomove=false`：必须立刻失败，不能继续"发成功但机器人不动"的伺服循环。
#[test]
fn enter_without_servo_mode_fails_fast() {
    let (mut robot, server) = fixture(vec![
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
    ]);
    let result =
        <_ as ControlWith<JointPositionControl<6>>>::control_with_flow(&mut robot, |_, _| {
            panic!("未真正进入伺服模式时不应调用控制器闭包")
        });
    let Err(error) = result else {
        panic!("expected enter failure");
    };
    assert!(
        error.to_string().contains("in_servomove=false"),
        "unexpected error: {error}"
    );
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 4);
    assert_exit(&requests);
}

/// §5.1 看门狗：10000 端口的状态里一出现报警/保护/急停，伺服会话必须立刻收尾。
///
/// 这里只给四条帧（进入 + 进伺服探测 + 退出 + 退伺服探测）：如果看门狗没生效，
/// 循环会去下发 `servo_j`（开环循环内不读 `get_data`），
/// mock 控制器就会因为"没有这一步"而卡住/断言失败。
#[test]
fn alarm_from_udp_state_aborts_servo_session() {
    let (mut robot, server) = fixture(vec![
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(true)),
        ("servo_move", ok()),
        ("is_in_servomove", in_servo(false)),
    ]);
    robot
        .robot_state
        .write()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
        .protective_stop[0] = true;

    let result =
        <_ as ControlWith<JointPositionControl<6>>>::control_with_flow(&mut robot, |_, _| {
            panic!("保护性停止期间不应再调用控制器闭包")
        });
    let Err(error) = result else {
        panic!("expected alarm error");
    };
    assert!(
        error.to_string().contains("保护性停止"),
        "unexpected error: {error}"
    );
    assert!(!robot.is_moving);
    let requests = server.join().unwrap();
    assert_eq!(requests.len(), 4);
    assert_exit(&requests);
}
