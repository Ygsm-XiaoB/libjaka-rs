//! 与 JAKA 控制器的 TCP 通道。
//!
//! 两个端口：10001 命令回执（同步的 `send_and_recv`，以及伺服用的"只发不收"
//! `send_only` + `try_recv`），10000 状态推送（后台线程读帧、解析后写入 `Arc<RwLock<S>>`）。
//!
//! 不变量：
//! - 一条 TCP 流里可能粘着多条回执。未消费的字节留在 `pending` 里交给下一次读取，
//!   否则下一条命令会读到上一条的回执（实测表现为 `missing field len` 与莫名其妙的读超时）。
//! - 回执按帧头的 `"len"` 字段切分（见 [`declared_len`]）；JAKA 的回执**末尾没有换行**。
//! - 10001 是单客户端连接、一问一答，所以驱动层必须保证"发一条、收一条"、
//!   会话结束前排空残留回执（[`NetWork::drain_frames`]），否则整条流从此错位。

use std::{
    // 分帧读取需要裸 `Read`（`read` / `read_exact`）
    // 回执按 `len` / JSON 完整度分帧，不按行读，因此用不到 `BufRead`
    io::{BufReader, Read, Write},
    // 状态通道是 TCP 连接 10000，不使用 `UdpSocket`
    net::TcpStream,
    sync::{Arc, Mutex, MutexGuard, RwLock},
};

use robot_behavior::{RobotException, RobotResult};

use crate::types::{CommandSerde, StateSerde};
// 状态通道连接的也是 TCP，端口号取 `PORT_STATE`
use crate::{PORT_CMD, PORT_STATE};

/// 状态通道（TCP 10000）的读超时与断线重连间隔。
/// 实测控制器约 20ms 推送一包，5s 收不到即视为断流。
const STATE_READ_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);
const STATE_RECONNECT_DELAY: std::time::Duration = std::time::Duration::from_secs(2);

/// 从已收到的字节里解析 JAKA 回执的 `"len": <总字节数>`。
///
/// JAKA 控制器（包括官方虚拟实机 `101.37.83.33`）的 TCP 回执形如
/// `{"len": 6824, "joint_actual_position": [...], ...}`，**整段就是一个 JSON，末尾没有换行**。
/// 所以不能按行读：`read_line` 会一直等到 socket 读超时（2s）才失败。
fn declared_len(buf: &[u8]) -> Option<usize> {
    // `len` 一定是回执的**第一个字段**；只在帧首判断，
    // 否则"上一条短回执 + 本条 get_data 回执"粘在一起时，会把前一条的字节数当成这一条的长度。
    let head_len = buf.len().min(64);
    let head = std::str::from_utf8(&buf[..head_len]).ok()?;
    let head = head.trim_start();
    if !head.starts_with("{\"len\"") {
        return None;
    }
    let idx = head.find("\"len\"")?;
    let rest = &head[idx + 5..];
    let colon = rest.find(':')?;
    let rest = rest[colon + 1..].trim_start();
    // 数字必须以"非数字字符"结尾才算完整（否则 `{"len": 68` 会被误判成 68）
    let end = rest.find(|c: char| !c.is_ascii_digit())?;
    if end == 0 {
        return None;
    }
    rest[..end].parse::<usize>().ok()
}

/// 尝试从缓冲区头部切出一帧。
///
/// 返回值 `(帧文本, 剩余字节)`。三条判据依次尝试：
/// 1. 有 `len` 字段（真机 / 虚拟实机）→ 按字节数精确切；
/// 2. 能流式解析出一个完整 JSON（mock 控制器）→ 按实际消耗的字节切；
/// 3. 已经有完整一行但解析不了（坏报文）→ 整行交回上层，让 `deserialize` 报错。
///
/// 三种情况都**不会多切**，剩余字节由调用方保存到下一条回执里，避免粘包丢帧。
fn take_frame(buf: &[u8]) -> Option<(String, Vec<u8>)> {
    // 吃掉回执之间的空行（mock 的 `\n`）
    let skip = buf
        .iter()
        .take_while(|byte| **byte == b'\n' || **byte == b'\r')
        .count();
    let body = &buf[skip..];
    if body.is_empty() {
        return None;
    }
    if let Some(need) = declared_len(body) {
        if body.len() < need {
            return None;
        }
        let (head, tail) = body.split_at(need);
        return Some((String::from_utf8_lossy(head).to_string(), tail.to_vec()));
    }
    // 流式解析：`StreamDeserializer` 能给出"第一个完整 JSON 值"实际消耗的字节数
    let mut stream =
        serde_json::Deserializer::from_slice(body).into_iter::<serde_json::Value>();
    if let Some(Ok(_)) = stream.next() {
        let used = stream.byte_offset().min(body.len());
        let (head, tail) = body.split_at(used);
        return Some((String::from_utf8_lossy(head).to_string(), tail.to_vec()));
    }
    if let Some(pos) = body.iter().position(|byte| *byte == b'\n') {
        let (head, tail) = body.split_at(pos + 1);
        return Some((String::from_utf8_lossy(head).to_string(), tail.to_vec()));
    }
    None
}

/// `JAKA_DEBUG_FRAMES=1` 时打印一条完整帧。
///
/// 三个通道共用：`10000`（状态推送）、`10001`（命令回执）、`10001-servo`（伺服的"只发不收"通道）。
/// 伺服通道也必须打印，否则 `servo_j` 被控制器拒绝（`0x1`）这类问题发生时，
/// 日志里看不到任何前后帧内容，无从判断是请求有问题还是回执错位。
///
/// 预览按**字符**截取：按字节切（`&frame[..90]`）一旦第 90 字节落在多字节字符中间会直接 panic。
fn debug_frame(tag: &str, frame: &str) {
    if crate::debug_frames_enabled() {
        let preview: String = frame.chars().take(90).collect();
        eprintln!("[frame {}] bytes={} head={:?}", tag, frame.len(), preview);
    }
}

/// 读取一条完整回执，未消费的字节留到下一次。
///
/// 10000 状态推送与 10001 命令回执共用本函数；`tag` 只进调试打印，
/// 必须能分清来源，否则定位"回执错位"时会看错帧。
fn read_frame(
    io: &mut BufReader<TcpStream>,
    pending: &mut Vec<u8>,
    tag: &str,
) -> RobotResult<String> {
    let mut buf = std::mem::take(pending);
    // 10000 端口的状态包实测 8515 字节（未初始化时 8205），
    // 单次读缓冲给到 32768，避免一包要分多次 `read` 拷贝。
    let mut chunk = [0u8; 32768];
    loop {
        if let Some((frame, rest)) = take_frame(&buf) {
            *pending = rest;
            if frame.trim().is_empty() {
                return Err(RobotException::NetworkError(
                    "控制器回执为空（连接可能已断开）".to_string(),
                ));
            }
            // 设置 JAKA_DEBUG_FRAMES=1 时打印每帧的大小与开头（`[frame 10000]` /
            // `[frame 10001]` / `[frame 10001-servo]`），用来定位"回执与命令错位"这类问题；
            // 正常运行时零开销：只读一次环境变量
            debug_frame(tag, &frame);
            return Ok(frame);
        }
        let read = io.read(&mut chunk)?;
        if read == 0 {
            return Err(RobotException::NetworkError(
                "控制器回执为空（连接可能已断开）".to_string(),
            ));
        }
        buf.extend_from_slice(&chunk[..read]);
    }
}

/// 丢弃多少次"不属于本命令的回执"之后就放弃重试。
const MAX_REDROP_FRAMES: usize = 3;

/// 从序列化后的请求里取 `cmdName`（取不到 = 不校验）。
fn request_cmd_name(payload: &str) -> Option<String> {
    let value: serde_json::Value = serde_json::from_str(payload.trim()).ok()?;
    value.get("cmdName")?.as_str().map(str::to_string)
}

/// 判断一条回执是不是 `req_name` 这条命令的。
///
/// 依据 2026-11-11 十次实机帧日志（`_analysis/R17_analyze_20261111_01/`）定的规则：
///
/// - **带 `cmdName`**：必须与请求一致。不一致就是上一条命令的迟到回执
///   （`servo_j` 末帧、或 `set_servo_move_filter` 前后多出的那包全量状态），**必须丢弃**。
/// - **不带 `cmdName`**：
///   - `get_data` 的回执本身就是整包状态，没有 `cmdName` → 接受；
///   - 控制器的**错误回执**也没有 `cmdName`（`{"errorCode":"1","errorMsg":"Exception: function call failed"}`，
///     例如 `wait_complete` 在固件上不支持时的回执）→ 接受，否则上层拿不到错误、退化成超时；
///   - 其余（没有 `errorCode`，或 `errorCode == "0"` 的"成功"回执却没有 `cmdName`）→ 丢弃。
fn frame_belongs_to(req_name: &str, resp: &str) -> bool {
    let Ok(value) = serde_json::from_str::<serde_json::Value>(resp.trim()) else {
        // 解析不出来就别在这里吞掉：交给后面的 `S::deserialize` 按原逻辑报错
        return true;
    };
    match value.get("cmdName").and_then(|v| v.as_str()) {
        Some(name) => name == req_name,
        None => {
            if req_name == "get_data" {
                return true;
            }
            matches!(
                value.get("errorCode").and_then(|v| v.as_str()),
                Some(code) if !code.is_empty() && code != "0"
            )
        }
    }
}

// ====================================================================== //
// 建连结果：给"签名不能返回错误"的构造路径留一个可读出口
//
// `RobotImpl::new` / `JakaA5::new` 固定是 `-> Self`（20 多个调用点依赖这个签名），
// 建连失败没有返回值可以承载原因。所以失败原因记进进程级槽位，由上层在建连后**立即**
// 查询一次，把"连不上"变成可读错误（应用层 `session.rs` 据此回菜单）。
//
// 为什么单一槽位不会串号：10001 是"后连替代前连"，一个进程只保留一条命令连接
// （见 `my_arm_app::public::session` 的不变量）；10000 状态通道同理只有一个读线程。
// ====================================================================== //

/// 命令通道（10001）最近一次建连失败的原因；`None` = 建连成功。
static CMD_CONNECT_ERROR: Mutex<Option<String>> = Mutex::new(None);

/// 状态通道（10000）最近一次连接失败的原因；`None` = 已连上（或从未失败）。
static STATE_CONNECT_ERROR: Mutex<Option<String>> = Mutex::new(None);

/// 命令通道建连失败的原因；`None` = 建连成功。
pub fn cmd_connect_error() -> Option<String> {
    match CMD_CONNECT_ERROR.lock() {
        Ok(guard) => guard.clone(),
        Err(poisoned) => poisoned.into_inner().clone(),
    }
}

/// 状态通道连接失败的原因；`None` = 已连上（或从未失败）。
///
/// 状态通道失败**不是**致命错误：新鲜度判据（`is_fresh` / `recv_at`）会自然失效，
/// 上层据此降级走 TCP。这个查询只用来把"为什么没有推送"讲清楚。
pub fn state_connect_error() -> Option<String> {
    match STATE_CONNECT_ERROR.lock() {
        Ok(guard) => guard.clone(),
        Err(poisoned) => poisoned.into_inner().clone(),
    }
}

fn set_cmd_connect_error(err: Option<String>) {
    let mut slot = match CMD_CONNECT_ERROR.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    };
    *slot = err;
}

fn set_state_connect_error(err: Option<String>) {
    let mut slot = match STATE_CONNECT_ERROR.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    };
    *slot = err;
}

/// 在当前线程上试连命令通道（10001），连不上直接返回可读的链路错误。
///
/// 用途：上层在建连前做一次"到底通不通"的判定，把失败当成 `Err` 处理。
/// 它连上就断——控制器 10001 是"后连替代前连"，所以**不能**拿它当长期连接，
/// 也不能在 `JakaA5::new` 之后调用（会把真正在用的那条踢下线）。
pub fn try_connect(ip: &str) -> RobotResult<()> {
    let target = format!("{ip}:{PORT_CMD}");
    TcpStream::connect(&target)
        .map(drop)
        .map_err(|err| RobotException::NetworkError(format!("连不上命令通道 {target}：{err}")))
}

/// 取命令通道的锁，**容忍中毒**。
///
/// 持锁线程 panic 后 `Mutex` 会中毒，但流里的字节没坏；这时继续用
/// `into_inner()` 里的守卫即可，`unwrap()` 只会把一次可恢复的失败放大成整条链路失效。
fn lock_io(tcp_cmd: &Arc<Mutex<BufReader<TcpStream>>>) -> MutexGuard<'_, BufReader<TcpStream>> {
    match tcp_cmd.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

/// 取粘包缓冲的锁，容忍中毒（理由同 [`lock_io`]）。
///
/// 锁顺序固定：先 `tcp_cmd` 再 `pending`，反过来会和 `send_and_recv` 构成死锁。
fn lock_pending(pending: &Mutex<Vec<u8>>) -> MutexGuard<'_, Vec<u8>> {
    match pending.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

#[derive(Default, Clone)]
pub struct NetWork {
    tcp_cmd: Option<Arc<Mutex<BufReader<TcpStream>>>>,
    /// 上一次读到的、尚未被消费的字节（TCP 粘包缓冲）。
    ///
    /// 少了这块，一次 `read` 读到的第二条回执会被直接丢掉，后续命令全部错位
    /// （实测表现为 `missing field len` 和莫名其妙的 10060 读超时）。
    pending: Arc<Mutex<Vec<u8>>>,
}

impl NetWork {
    #[cfg(test)]
    pub(crate) fn from_test_stream(stream: TcpStream) -> Self {
        // `tcp_cmd` 是 `BufReader<TcpStream>`，测试构造也要包一层 BufReader
        Self {
            tcp_cmd: Some(Arc::new(Mutex::new(BufReader::new(stream)))),
            pending: Arc::new(Mutex::new(Vec::new())),
        }
    }
    /// 建立命令通道（10001）连接，失败**返回**链路错误而不是 panic。
    ///
    /// 建连在当前线程上做，所以调用方能当场拿到失败原因；读超时 2s 防止断网死锁，
    /// `nodelay` 关闭 Nagle 以降低指令下发延迟（两者失败同样返回 `Err`：
    /// 没有超时的流会让"控制器不回包"变成永久阻塞，比建连失败更难查）。
    pub fn try_new(ip: &str) -> RobotResult<NetWork> {
        let target = format!("{ip}:{PORT_CMD}");
        let stream = TcpStream::connect(&target).map_err(|err| {
            RobotException::NetworkError(format!("连不上命令通道 {target}：{err}"))
        })?;
        stream
            .set_read_timeout(Some(std::time::Duration::from_secs(2)))
            .map_err(|err| {
                RobotException::NetworkError(format!("设置命令通道 {target} 读超时失败：{err}"))
            })?;
        stream.set_nodelay(true).map_err(|err| {
            RobotException::NetworkError(format!("设置命令通道 {target} 的 nodelay 失败：{err}"))
        })?;
        let reader = BufReader::new(stream);
        Ok(NetWork {
            tcp_cmd: Some(Arc::new(Mutex::new(reader))),
            pending: Arc::new(Mutex::new(Vec::new())),
        })
    }

    /// 建连（**不返回错误**）。
    ///
    /// `JakaA5::new` / `RobotImpl::new` 的签名固定为 `-> Self`，无法把失败往上抛，
    /// 所以这里失败时：记下原因（上层用 [`cmd_connect_error`] 读）、打印一行
    /// `[驱动]` 告警，并返回一条"未建连"的通道——之后所有命令都直接返回
    /// `NetworkError("TCP command stream is not initialized")`，
    /// **不再 panic**（原先 `connect(..).unwrap()` 会直接带走整个进程，
    /// 应用层只能靠在建连前自己探端口来规避）。
    pub fn new(ip: &str) -> NetWork {
        match Self::try_new(ip) {
            Ok(net) => {
                // 清掉上一次的失败记录：本进程已经连上了
                set_cmd_connect_error(None);
                net
            }
            Err(err) => {
                let message = err.to_string();
                eprintln!(
                    "[驱动] 命令通道 {ip}:{PORT_CMD} 建连失败：{message}；后续命令将直接返回链路错误"
                );
                set_cmd_connect_error(Some(message));
                NetWork {
                    tcp_cmd: None,
                    pending: Arc::new(Mutex::new(Vec::new())),
                }
            }
        }
    }
    // 状态通道是 **TCP 连接 10000**，不是 UDP 监听。
    //
    // 实测（2026-11-02，JAKA A5 真机）：
    // - 控制器在 TCP 10000 上按 `port10000_delay_ms` 周期主动推送整包 JSON，
    //   实测约 20ms 一包、8515 字节（`{"len":8515,"joint_actual_position":[...],...}`），
    //   与 10001 的 `get_joint_pos` / `get_actual_tcp_pos` 完全一致；
    // - UDP 10000 五秒零包——协议手册里 "UDP" 只出现在 EDG 的 `set_edg_stat_port`，
    //   10000 从来不是 UDP，`UdpSocket::bind("0.0.0.0:10000")` 永远收不到数据。
    //
    // 行为：连接/读取失败后 2s 自动重连，不阻塞 `JakaA5::new`；解析失败只丢该帧。
    // 连接失败的原因记进 [`state_connect_error`]（上层可读），连上后清空；
    // 线程本身不 panic、不退出——重连是这里的不变量，退出等于放弃推送。
    // 返回的 `Arc<RwLock<S>>` 是共享的最新状态，由后台线程持续覆盖。
    pub fn state_connect<S>(ip: &str) -> Arc<RwLock<S>>
    where
        S: Default + StateSerde + Send + Sync + 'static,
    {
        let state = Arc::new(RwLock::new(S::default()));
        let ip_owned = ip.to_string();
        let state_clone = Arc::clone(&state);
        std::thread::spawn(move || {
            loop {
                let target = format!("{}:{}", ip_owned, PORT_STATE);
                let stream = match TcpStream::connect(&target) {
                    Ok(stream) => stream,
                    Err(err) => {
                        let message =
                            format!("连不上状态通道 {target}：{err}（2s 后重试）");
                        eprintln!("[驱动] {message}");
                        set_state_connect_error(Some(message));
                        std::thread::sleep(STATE_RECONNECT_DELAY);
                        continue;
                    }
                };
                // 连上了：清掉失败记录，上层据此区分"从没连上"与"中途断过"
                set_state_connect_error(None);
                // 实测 ~20ms 一包，5s 收不到即视为断流
                let _ = stream.set_read_timeout(Some(STATE_READ_TIMEOUT));
                let _ = stream.set_nodelay(true);
                let mut reader = BufReader::new(stream);
                let mut pending: Vec<u8> = Vec::new();
                loop {
                    match read_frame(&mut reader, &mut pending, "10000") {
                        Ok(frame) => {
                            // 解析失败必须只丢这一帧，不能把状态线程带崩
                            let parsed =
                                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                    S::state_from_str(&frame)
                                }));
                            match parsed {
                                Ok(mut parsed_state) => {
                                    // 记录本机接收时刻，供上层判断数据是否新鲜
                                    parsed_state.touch();
                                    if let Ok(mut write_guard) = state_clone.write() {
                                        *write_guard = parsed_state;
                                    }
                                }
                                Err(_) => {
                                    static ONCE: std::sync::Once = std::sync::Once::new();
                                    ONCE.call_once(|| {
                                        eprintln!(
                                            "[状态通道] 状态帧解析失败，已丢弃（同类错误不再重复打印）"
                                        );
                                    });
                                }
                            }
                        }
                        Err(err) => {
                            eprintln!("[状态通道] 读取 {target} 失败：{err:?}，2s 后重连");
                            break;
                        }
                    }
                }
                std::thread::sleep(STATE_RECONNECT_DELAY);
            }
        });
        state
    }
    // 保证每次 deserialize 的永远是一条完整、独立的 JSON 报文。
    //
    // 失败语义：链路错误 / 回执为空 / 反序列化失败都返回 `Err`，不做重试；
    // 会话层面的重试由上层决定。
    pub fn send_and_recv<D, S>(&mut self, data: D) -> RobotResult<S>
    where
        D: CommandSerde,
        S: CommandSerde,
    {
        if let Some(tcp_cmd) = &mut self.tcp_cmd {
            let data = data.serialize();
            // 先记下本命令的 `cmdName`，读完回执要用它做归属校验
            let req_name = request_cmd_name(&data);
            // 从写指令到读回执，全程只拿一次锁！
            let mut io = lock_io(tcp_cmd);
            // 粘包缓冲也要一起加锁（锁顺序固定：先 tcp_cmd 再 pending）
            let mut pending = lock_pending(&self.pending);
            // 打印请求，和 `[frame]` 配对即可看出回执是否错位
            if crate::debug_frames_enabled() {
                eprintln!("[req ] {}", &data[..data.len().min(110)]);
            }
            // 报文和换行必须**一次性**写出。`set_nodelay(true)` 之后分两次 `write_all`
            // 会被拆成两个 TCP 段，JAKA 虚拟实机会把孤立的 `\n` 当成一条新请求，回
            // `{"errorCode":"1","errorMsg":"Exception: function call failed"}`（没有 cmdName）——
            // 这条错误回执会被下一条命令读走，于是后面全部错位（表现为 `missing field len`）。
            let mut payload = data.into_bytes();
            payload.push(b'\n');
            io.get_mut().write_all(&payload)?;
            io.get_mut().flush()?;
            // 回执没有行尾换行（见 `declared_len` 注释），所以按帧切而不是 `read_line`；
            // `read_line` 会一直等到 socket 读超时，所有指令都失败。
            let mut resp = read_frame(&mut io, &mut pending, "10001")?;

            // 回执归属校验：控制器偶发把"上一条命令的迟到回执"
            // 或"一包全量状态"塞在本命令的回执位置（见 `frame_belongs_to` 注释）。
            // 这类帧会被 `DefaultState` 的宽容解析（只认 errorCode/errorMsg）吞掉，
            // 然后把真正的回执顶给下一条命令，整条流从此错位——
            // 实机表现就是段间 `missing field len`。所以读到这里先验归属，
            // 不匹配就当场丢弃重读，最多丢 `MAX_REDROP_FRAMES` 次。
            if let Some(name) = req_name.as_deref() {
                let mut dropped = 0usize;
                while !frame_belongs_to(name, &resp) {
                    if dropped >= MAX_REDROP_FRAMES {
                        eprintln!(
                            "[回执错位] 连续丢弃 {} 帧仍未等到 `{name}` 的回执，放弃重试",
                            MAX_REDROP_FRAMES
                        );
                        break;
                    }
                    dropped += 1;
                    let preview: String = resp.chars().take(80).collect();
                    eprintln!(
                        "[回执错位] 丢弃不属于 `{name}` 的回执（第 {dropped}/{MAX_REDROP_FRAMES} 次）：{preview}"
                    );
                    resp = read_frame(&mut io, &mut pending, "10001")?;
                }
            }

            // 必须反序列化**回执** `resp`。上面序列化出来的 `data` 是请求，
            // 拿它当响应解析只会得到错误字段或直接失败。
            if resp.trim().is_empty() {
                return Err(RobotException::NetworkError(
                    "控制器回执为空（连接可能已断开）".to_string(),
                ));
            }
            
            /* let data = data.serialize();
            #[cfg(feature = "debug")]
            println!("Sending command: {}", data);
            tcp_cmd.lock().unwrap().write_all(data.as_bytes())?;
            let mut buffer = [0; 1024 * 10];
            let size = tcp_cmd.lock().unwrap().read(&mut buffer)?;
            let data = std::str::from_utf8(&buffer[..size])
                .map_err(|err| RobotException::DeserializeError(err.to_string()))?;
            #[cfg(feature = "debug")]
            println!("Received response: {}", data); */
            
            // 解析回执 `resp`，而不是请求 `data`
            let data = S::deserialize(resp.trim())?;
            Ok(data)
        } else {
            Err(RobotException::NetworkError(
                "TCP command stream is not initialized".to_string(),
            ))
        }
    }

    // ====================================================================== //
    // 伺服帧"只发不收"通道
    //
    // 背景（2026-11-06 实机探针，`_analysis/R13_analyze_20261106_01/`）：
    // - 单条 `servo_j` 的往返 RTT 中位 **7.2 ms**，而控制周期是 **8 ms**；
    // - 每帧 `send_and_recv` 同步等回执，等于把 7.2ms 塞进 8ms 周期，
    //   余量只剩 0.8ms → 偶发帧落到两拍（探针组 A：间隔 p95 **16.39ms**，约 1% 帧超时）；
    // - 同一条 8ms 网格改用"只发不收"：间隔 p95 **8.27ms**、末端残差 0.1 点（探针组 B）。
    //
    // 用法：`send_only` 发当前帧 → 下一帧开头 `try_recv` 取上一帧回执（错误检测延后一帧）。
    // ⚠️ **会话结束前必须 `drain_frames`**，否则残留回执会被下一条命令
    // （`servo_move(relFlag:0)`）当成自己的回执读走，整条流从此错位。
    // ====================================================================== //

    /// 只写不读：发一条命令，不等待回执。
    ///
    /// 回执要由后续的 [`Self::try_recv`] / [`Self::drain_frames`] 取走，否则留在 TCP 流里。
    pub fn send_only<D>(&mut self, data: D) -> RobotResult<()>
    where
        D: CommandSerde,
    {
        let data = data.serialize();
        let tcp_cmd = self.tcp_cmd.as_ref().ok_or_else(|| {
            RobotException::NetworkError("TCP command stream is not initialized".to_string())
        })?;
        let mut io = lock_io(tcp_cmd);
        write_payload(&mut io, &data)
    }

    /// 在 `budget` 内尝试取一条已到达的回执。
    ///
    /// 返回 `None` = 此刻没有完整回执（不是错误）；`Some(Err(..))` = 链路/解析错误。
    /// 读超时被临时压到 `budget`，由 [`Self::drain_frames`] 恢复成 2s。
    pub fn try_recv<P>(&mut self, budget: std::time::Duration) -> Option<RobotResult<P>>
    where
        P: CommandSerde,
    {
        let tcp_cmd = self.tcp_cmd.clone()?;
        let mut io = lock_io(&tcp_cmd);
        let mut pending = lock_pending(&self.pending);
        let _ = io.get_mut().set_read_timeout(Some(budget));
        match try_read_frame(&mut io, &mut pending) {
            None => None,
            Some(Err(err)) => Some(Err(err)),
            Some(Ok(frame)) => {
                if frame.trim().is_empty() {
                    return Some(Err(RobotException::NetworkError(
                        "控制器回执为空（连接可能已断开）".to_string(),
                    )));
                }
                Some(P::deserialize(frame.trim()))
            }
        }
    }

    /// 排空未取的回执：**以"取空"为准**，`window` 只是安全上限。
    ///
    /// 不能按条数取：驱动层自己记的 `unacked` 可能与控制器真实回执数不符
    /// （会话退出时 `unacked == 1`，而控制器其实已经回了 2 帧），取够条数就收手，
    /// 多出来的那一帧留在 TCP 流里，被下一条命令（`servo_move` / `get_joint_pos`）
    /// 当成自己的回执读走，表现为整条流错位
    /// （2026-11-06 22:29 两次实机失败：`Deserialize error: missing field len`）。
    ///
    /// 所以：只要还能取出回执就继续取，**连续一次取不到才算取空**；
    /// `min_frames` 只表示"至少尝试拿到这么多条"，`window` 是总时间上限
    /// （链路异常时不至于卡死）。`unacked` 少记时也能排干净。
    /// 结束时把读超时恢复成 2s（`NetWork::new` 的默认值）。
    pub fn drain_frames<P>(&mut self, min_frames: usize, window: std::time::Duration) -> usize
    where
        P: CommandSerde,
    {
        let start = std::time::Instant::now();
        // 每条回执的等待预算：正常情况下回执早就到了，这里只是"顺手取走"
        let per_try = std::time::Duration::from_millis(2);
        let mut consumed = 0usize;
        loop {
            let left = window.saturating_sub(start.elapsed());
            if left.is_zero() {
                break;
            }
            match self.try_recv::<P>(per_try.min(left)) {
                // 坏帧也算被消费掉了（它的字节已经从流里取走）
                Some(_) => consumed += 1,
                None => {
                    // 这一刻流里没有更多数据：
                    // - 已经拿到期望条数 → 确实排空了，收工；
                    // - 还没拿到期望条数 → 可能只是回执还在路上，窗口内再试一次。
                    if consumed >= min_frames || left <= per_try {
                        break;
                    }
                }
            }
        }
        // 恢复默认读超时，避免"只发不收"的短超时泄漏到后续命令
        if let Some(tcp_cmd) = &self.tcp_cmd {
            let io = lock_io(tcp_cmd);
            let _ = io.get_ref().set_read_timeout(Some(std::time::Duration::from_secs(2)));
        }
        consumed
    }
}

/// 把一条已序列化的报文（+ 换行）**一次性**写出。
///
/// 不能拆成两次 `write_all`：`set_nodelay(true)` 之后两段会被分成两个 TCP 段，
/// JAKA 虚拟实机会把孤立的换行当成新请求，回一条没有 `cmdName` 的
/// `function call failed`；这条错误回执会被下一条命令读走，导致全部错位。
/// `send_and_recv` 里有等价逻辑，本函数只服务伺服通道，避免两处写法漂移。
fn write_payload(io: &mut BufReader<TcpStream>, data: &str) -> RobotResult<()> {
    let mut payload = data.as_bytes().to_vec();
    payload.push(b'\n');
    io.get_mut().write_all(&payload)?;
    io.get_mut().flush()?;
    Ok(())
}

/// 非阻塞语义地读一帧：没有完整回执就返回 `None`。
///
/// 与 [`read_frame`] 的区别：后者一直阻塞到拿齐一帧（最长 2s）；
/// 这里只读一次，拿不全就返回 `None`，由调用方在下一个 8ms 周期再试。
fn try_read_frame(
    io: &mut BufReader<TcpStream>,
    pending: &mut Vec<u8>,
) -> Option<RobotResult<String>> {
    if let Some((frame, rest)) = take_frame(pending) {
        *pending = rest;
        // 伺服通道的帧也进 `JAKA_DEBUG_FRAMES` 日志（标签 `10001-servo`）
        debug_frame("10001-servo", &frame);
        return Some(Ok(frame));
    }
    let mut chunk = [0u8; 16384];
    match io.read(&mut chunk) {
        Ok(0) => Some(Err(RobotException::NetworkError(
            "控制器回执为空（连接可能已断开）".to_string(),
        ))),
        Ok(n) => {
            pending.extend_from_slice(&chunk[..n]);
            match take_frame(pending) {
                Some((frame, rest)) => {
                    *pending = rest;
                    // 同上
                    debug_frame("10001-servo", &frame);
                    Some(Ok(frame))
                }
                // 半帧：字节已留在 `pending`，下个周期继续拼
                None => None,
            }
        }
        Err(err)
            if matches!(
                err.kind(),
                std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
            ) =>
        {
            None
        }
        Err(err) => Some(Err(err.into())),
    }
}
