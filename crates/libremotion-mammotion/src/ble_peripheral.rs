//! Zero-BlueZ pure-Rust Linux `AF_BLUETOOTH` GATT peripheral for Mammotion BluFi.
//! Serves GAP (0x1800), GATT (0x1801), and BluFi (0xFFFF with 0xFF01 write / 0xFF02 notify).

#[cfg(not(target_os = "linux"))]
pub async fn run_mammotion_ble_peripheral(
    _creds: crate::config::MammotionDeviceCreds,
    controller: std::sync::Arc<crate::config::MammotionCompatController>,
    _backend: libremotion_esphome::SharedBackend,
) {
    controller.set_ble_state(false, false, "BLE peripheral requires Linux AF_BLUETOOTH");
    loop {
        controller.wait_ble_change().await;
    }
}

#[cfg(target_os = "linux")]
mod linux_ble {
    use crate::blufi::BlufiSession;
    use crate::config::{MammotionCompatController, MammotionDeviceCreds};
    use libremotion_esphome::SharedBackend;
    use std::ffi::{c_int, c_uint, c_ulong, c_void};
    use std::io;
    use std::os::unix::io::{AsFd, AsRawFd, BorrowedFd, FromRawFd, OwnedFd, RawFd};
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::unix::AsyncFd;

    const AF_BLUETOOTH: c_int = 31;
    const SOCK_RAW: c_int = 3;
    const SOCK_SEQPACKET: c_int = 5;
    const SOCK_NONBLOCK: c_int = 0o4000;
    const SOCK_CLOEXEC: c_int = 0o2000000;
    const BTPROTO_L2CAP: c_int = 0;
    const BTPROTO_HCI: c_int = 1;
    const SOL_BLUETOOTH: c_int = 274;
    const SOL_HCI: c_int = 0;
    const BT_SECURITY: c_int = 4;
    const BT_SECURITY_LOW: u8 = 1;
    const HCI_FILTER: c_int = 2;
    const BDADDR_LE_PUBLIC: u8 = 1;
    const ATT_CID: u16 = 4;
    const HCIDEVUP: c_ulong = 0x4004_48c9;
    const EALREADY: i32 = 114;

    // ATT opcodes
    const ATT_OP_ERROR_RSP: u8 = 0x01;
    const ATT_OP_MTU_REQ: u8 = 0x02;
    const ATT_OP_MTU_RSP: u8 = 0x03;
    const ATT_OP_FIND_INFO_REQ: u8 = 0x04;
    const ATT_OP_FIND_INFO_RSP: u8 = 0x05;
    const ATT_OP_FIND_BY_TYPE_REQ: u8 = 0x06;
    const ATT_OP_FIND_BY_TYPE_RSP: u8 = 0x07;
    const ATT_OP_READ_BY_TYPE_REQ: u8 = 0x08;
    const ATT_OP_READ_BY_TYPE_RSP: u8 = 0x09;
    const ATT_OP_READ_REQ: u8 = 0x0A;
    const ATT_OP_READ_RSP: u8 = 0x0B;
    const ATT_OP_READ_BLOB_REQ: u8 = 0x0C;
    const ATT_OP_READ_BLOB_RSP: u8 = 0x0D;
    const ATT_OP_READ_BY_GROUP_REQ: u8 = 0x10;
    const ATT_OP_READ_BY_GROUP_RSP: u8 = 0x11;
    const ATT_OP_WRITE_REQ: u8 = 0x12;
    const ATT_OP_WRITE_RSP: u8 = 0x13;
    const ATT_OP_HANDLE_NOTIFY: u8 = 0x1B;
    const ATT_OP_WRITE_CMD: u8 = 0x52;

    const ATT_ERR_INVALID_HANDLE: u8 = 0x01;
    const ATT_ERR_REQ_NOT_SUPPORTED: u8 = 0x06;
    const ATT_ERR_ATTR_NOT_FOUND: u8 = 0x0A;

    const SERVER_MTU: u16 = 247;

    #[repr(C)]
    struct SockAddrHci {
        hci_family: u16,
        hci_dev: u16,
        hci_channel: u16,
    }

    #[repr(C)]
    struct SockAddrL2 {
        l2_family: u16,
        l2_psm: u16,
        l2_bdaddr: [u8; 6],
        l2_cid: u16,
        l2_bdaddr_type: u8,
    }

    #[repr(C)]
    struct BtSecurity {
        level: u8,
        key_size: u8,
    }

    #[repr(C)]
    struct HciFilter {
        type_mask: u32,
        event_mask: [u32; 2],
        opcode: u16,
    }

    extern "C" {
        fn socket(domain: c_int, ty: c_int, protocol: c_int) -> c_int;
        fn bind(fd: c_int, addr: *const c_void, addrlen: u32) -> c_int;
        fn listen(fd: c_int, backlog: c_int) -> c_int;
        fn accept4(fd: c_int, addr: *mut c_void, addrlen: *mut u32, flags: c_int) -> c_int;
        fn setsockopt(
            fd: c_int,
            level: c_int,
            optname: c_int,
            optval: *const c_void,
            optlen: u32,
        ) -> c_int;
        fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
        fn read(fd: c_int, buf: *mut c_void, count: usize) -> isize;
        fn write(fd: c_int, buf: *const c_void, count: usize) -> isize;
    }

    fn open_hci0() -> io::Result<OwnedFd> {
        let fd = unsafe { socket(AF_BLUETOOTH, SOCK_RAW | SOCK_CLOEXEC, BTPROTO_HCI) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let owned = unsafe { OwnedFd::from_raw_fd(fd) };

        let rc = unsafe { ioctl(owned.as_raw_fd(), HCIDEVUP, 0 as c_uint) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() != Some(EALREADY) {
                return Err(err);
            }
        }

        let addr = SockAddrHci {
            hci_family: AF_BLUETOOTH as u16,
            hci_dev: 0,
            hci_channel: 0,
        };
        if unsafe {
            bind(
                owned.as_raw_fd(),
                &addr as *const _ as *const c_void,
                std::mem::size_of::<SockAddrHci>() as u32,
            )
        } < 0
        {
            return Err(io::Error::last_os_error());
        }

        let filter = HciFilter {
            type_mask: 0x10, // HCI_EVENT_PKT
            event_mask: [0x0000_4000, 0], // EVT_CMD_COMPLETE
            opcode: 0,
        };
        let _ = unsafe {
            setsockopt(
                owned.as_raw_fd(),
                SOL_HCI,
                HCI_FILTER,
                &filter as *const _ as *const c_void,
                std::mem::size_of::<HciFilter>() as u32,
            )
        };
        Ok(owned)
    }

    fn hci_le_cmd(fd: RawFd, ocf: u16, params: &[u8]) -> io::Result<()> {
        let opcode: u16 = (0x08u16 << 10) | ocf;
        let mut pkt = Vec::with_capacity(4 + params.len());
        pkt.push(0x01); // HCI_COMMAND_PKT
        pkt.extend_from_slice(&opcode.to_le_bytes());
        pkt.push(params.len() as u8);
        pkt.extend_from_slice(params);
        let n = unsafe { write(fd, pkt.as_ptr() as *const c_void, pkt.len()) };
        if n < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    fn set_advertising_enabled(fd: RawFd, device_name: &str, enable: bool) -> io::Result<()> {
        if !enable {
            return hci_le_cmd(fd, 0x000A, &[0x00]);
        }

        // Disable before updating parameters/data.
        let _ = hci_le_cmd(fd, 0x000A, &[0x00]);

        // LE Set Advertising Parameters (100..160ms, ADV_IND, public addr, all 3 channels).
        let adv_params: [u8; 15] = [
            0xA0, 0x00, // min interval
            0x00, 0x01, // max interval
            0x00, // ADV_IND
            0x00, // own_addr_type public
            0x00, // peer_addr_type
            0, 0, 0, 0, 0, 0, // peer addr
            0x07, // channels 37,38,39
            0x00, // filter policy
        ];
        hci_le_cmd(fd, 0x0006, &adv_params)?;

        let name_bytes = device_name.as_bytes();
        let max_name = name_bytes.len().min(22);
        let mut adv_data = [0u8; 32];
        // Flags (0x06) + Complete 16-bit Service UUID (0xFFFF) + Complete Local Name
        let mut pos = 1usize;
        adv_data[pos..pos + 3].copy_from_slice(&[0x02, 0x01, 0x06]);
        pos += 3;
        adv_data[pos..pos + 4].copy_from_slice(&[0x03, 0x03, 0xFF, 0xFF]);
        pos += 4;
        adv_data[pos] = (1 + max_name) as u8;
        adv_data[pos + 1] = 0x09;
        adv_data[pos + 2..pos + 2 + max_name].copy_from_slice(&name_bytes[..max_name]);
        pos += 2 + max_name;
        adv_data[0] = (pos - 1) as u8;
        hci_le_cmd(fd, 0x0008, &adv_data)?;

        let mut scan_rsp = [0u8; 32];
        let sr_name = name_bytes.len().min(29);
        scan_rsp[0] = (2 + sr_name) as u8;
        scan_rsp[1] = (1 + sr_name) as u8;
        scan_rsp[2] = 0x09;
        scan_rsp[3..3 + sr_name].copy_from_slice(&name_bytes[..sr_name]);
        hci_le_cmd(fd, 0x0009, &scan_rsp)?;

        hci_le_cmd(fd, 0x000A, &[0x01])
    }

    struct L2capSocket(OwnedFd);

    impl AsRawFd for L2capSocket {
        fn as_raw_fd(&self) -> RawFd {
            self.0.as_raw_fd()
        }
    }

    impl AsFd for L2capSocket {
        fn as_fd(&self) -> BorrowedFd<'_> {
            self.0.as_fd()
        }
    }

    fn bind_att_listener() -> io::Result<AsyncFd<L2capSocket>> {
        let fd = unsafe {
            socket(
                AF_BLUETOOTH,
                SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC,
                BTPROTO_L2CAP,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let owned = unsafe { OwnedFd::from_raw_fd(fd) };

        let sec = BtSecurity {
            level: BT_SECURITY_LOW,
            key_size: 0,
        };
        let _ = unsafe {
            setsockopt(
                owned.as_raw_fd(),
                SOL_BLUETOOTH,
                BT_SECURITY,
                &sec as *const _ as *const c_void,
                std::mem::size_of::<BtSecurity>() as u32,
            )
        };

        let addr = SockAddrL2 {
            l2_family: AF_BLUETOOTH as u16,
            l2_psm: 0,
            l2_bdaddr: [0u8; 6],
            l2_cid: ATT_CID.to_le(),
            l2_bdaddr_type: BDADDR_LE_PUBLIC,
        };
        if unsafe {
            bind(
                owned.as_raw_fd(),
                &addr as *const _ as *const c_void,
                std::mem::size_of::<SockAddrL2>() as u32,
            )
        } < 0
        {
            return Err(io::Error::last_os_error());
        }
        if unsafe { listen(owned.as_raw_fd(), 4) } < 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `owned` is owned solely by `AsyncFd` and never closed externally.
        Ok(unsafe { AsyncFd::register(L2capSocket(owned)) }?)
    }

    fn try_accept_att(listener: &L2capSocket) -> io::Result<OwnedFd> {
        let mut addr = std::mem::MaybeUninit::<SockAddrL2>::zeroed();
        let mut len = std::mem::size_of::<SockAddrL2>() as u32;
        let fd = unsafe {
            accept4(
                listener.as_raw_fd(),
                addr.as_mut_ptr() as *mut c_void,
                &mut len,
                SOCK_NONBLOCK | SOCK_CLOEXEC,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(unsafe { OwnedFd::from_raw_fd(fd) })
    }

    fn att_err(req_op: u8, handle: u16, code: u8) -> Vec<u8> {
        vec![
            ATT_OP_ERROR_RSP,
            req_op,
            (handle & 0xff) as u8,
            (handle >> 8) as u8,
            code,
        ]
    }

    fn send_att(fd: RawFd, pkt: &[u8]) -> io::Result<()> {
        let n = unsafe { write(fd, pkt.as_ptr() as *const c_void, pkt.len()) };
        if n < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub async fn run_mammotion_ble_peripheral(
        creds: MammotionDeviceCreds,
        controller: Arc<MammotionCompatController>,
        backend: SharedBackend,
    ) {
        let mut backoff = 3u64;
        loop {
            if !controller.snapshot().ble_enabled {
                controller.set_ble_state(false, false, "BLE bridge disabled");
                controller.wait_ble_change().await;
                backoff = 3;
                continue;
            }

            let hci = match open_hci0() {
                Ok(h) => h,
                Err(e) => {
                    controller.set_ble_state(false, false, format!("hci0 unavailable: {}", e));
                    tokio::select! {
                        _ = tokio::time::sleep(Duration::from_secs(backoff)) => {}
                        _ = controller.wait_ble_change() => {}
                    }
                    backoff = (backoff * 2).min(30);
                    continue;
                }
            };

            let listener = match bind_att_listener() {
                Ok(l) => l,
                Err(e) => {
                    controller.set_ble_state(false, false, format!("L2CAP ATT bind error: {}", e));
                    tokio::select! {
                        _ = tokio::time::sleep(Duration::from_secs(backoff)) => {}
                        _ = controller.wait_ble_change() => {}
                    }
                    backoff = (backoff * 2).min(30);
                    continue;
                }
            };

            backoff = 3;
            if let Err(e) = set_advertising_enabled(hci.as_raw_fd(), &creds.device_name, true) {
                controller.set_ble_state(false, false, format!("BLE advertising failed: {}", e));
                tokio::select! {
                    _ = tokio::time::sleep(Duration::from_secs(5)) => {}
                    _ = controller.wait_ble_change() => {}
                }
                continue;
            }
            controller.set_ble_state(true, false, format!("BLE advertising as {}", creds.device_name));

            loop {
                let conn_opt = tokio::select! {
                    _ = controller.wait_ble_change() => {
                        if !controller.snapshot().ble_enabled {
                            let _ = set_advertising_enabled(hci.as_raw_fd(), &creds.device_name, false);
                            controller.set_ble_state(false, false, "BLE bridge disabled");
                            break;
                        }
                        continue;
                    }
                    ready = listener.readable() => {
                        match ready {
                            Ok(mut guard) => {
                                match guard.try_io(|inner| try_accept_att(inner.get_ref())) {
                                    Ok(Ok(fd)) => Some(fd),
                                    Ok(Err(_)) => None,
                                    Err(_) => None,
                                }
                            }
                            Err(_) => break,
                        }
                    }
                };

                let Some(client_fd) = conn_opt else {
                    continue;
                };
                controller.set_ble_state(false, true, "BLE client connected");
                let _ = handle_att_client(client_fd, &creds, &controller, &backend).await;
                if controller.snapshot().ble_enabled {
                    let _ = set_advertising_enabled(hci.as_raw_fd(), &creds.device_name, true);
                    controller.set_ble_state(true, false, format!("BLE advertising as {}", creds.device_name));
                } else {
                    let _ = set_advertising_enabled(hci.as_raw_fd(), &creds.device_name, false);
                    controller.set_ble_state(false, false, "BLE bridge disabled");
                    break;
                }
            }
        }
    }

    async fn handle_att_client(
        fd: OwnedFd,
        creds: &MammotionDeviceCreds,
        controller: &Arc<MammotionCompatController>,
        backend: &SharedBackend,
    ) -> io::Result<()> {
        // SAFETY: `fd` is owned solely by `AsyncFd` and never closed externally.
        let async_fd = unsafe { AsyncFd::register(L2capSocket(fd)) }?;
        let mut blufi = BlufiSession::new(16);
        let mut notify_enabled = false;
        let mut last_tx: Vec<u8> = Vec::new();
        let mut buf = [0u8; 512];

        loop {
            let n = tokio::select! {
                _ = controller.wait_ble_change() => {
                    if !controller.snapshot().ble_enabled {
                        return Ok(());
                    }
                    continue;
                }
                ready = async_fd.readable() => {
                    let mut guard = ready?;
                    match guard.try_io(|inner| {
                        let r = unsafe {
                            read(
                                inner.get_ref().as_raw_fd(),
                                buf.as_mut_ptr() as *mut c_void,
                                buf.len(),
                            )
                        };
                        if r < 0 {
                            Err(io::Error::last_os_error())
                        } else {
                            Ok(r as usize)
                        }
                    }) {
                        Ok(Ok(0)) => return Ok(()),
                        Ok(Ok(n)) => n,
                        Ok(Err(e)) => return Err(e),
                        Err(_) => continue,
                    }
                }
            };

            let req = &buf[..n];
            if req.is_empty() {
                continue;
            }
            let op = req[0];
            let raw_fd = async_fd.get_ref().as_raw_fd();

            match op {
                ATT_OP_MTU_REQ if req.len() >= 3 => {
                    let client_mtu = u16::from_le_bytes([req[1], req[2]]);
                    let agreed = client_mtu.clamp(23, SERVER_MTU);
                    blufi.set_att_mtu(agreed);
                    let mut rsp = [0u8; 3];
                    rsp[0] = ATT_OP_MTU_RSP;
                    rsp[1..3].copy_from_slice(&SERVER_MTU.to_le_bytes());
                    let _ = send_att(raw_fd, &rsp);
                }

                // Primary service discovery (0x2800).
                ATT_OP_READ_BY_GROUP_REQ if req.len() >= 7 => {
                    let start = u16::from_le_bytes([req[1], req[2]]);
                    let end = u16::from_le_bytes([req[3], req[4]]);
                    let uuid = u16::from_le_bytes([req[5], req[6]]);
                    if uuid != 0x2800 {
                        let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                        continue;
                    }
                    let services: [(u16, u16, u16); 3] = [
                        (0x0001, 0x0003, 0x1800), // GAP
                        (0x0004, 0x0005, 0x1801), // GATT
                        (0x0006, 0x000B, 0xFFFF), // Mammotion BluFi
                    ];
                    let mut rsp = vec![ATT_OP_READ_BY_GROUP_RSP, 6];
                    for (s, e, u) in services {
                        if s >= start && s <= end {
                            rsp.extend_from_slice(&s.to_le_bytes());
                            rsp.extend_from_slice(&e.to_le_bytes());
                            rsp.extend_from_slice(&u.to_le_bytes());
                        }
                    }
                    if rsp.len() == 2 {
                        let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                    } else {
                        let _ = send_att(raw_fd, &rsp);
                    }
                }

                // Characteristic discovery (0x2803) or direct Device Name (0x2A00).
                ATT_OP_READ_BY_TYPE_REQ if req.len() >= 7 => {
                    let start = u16::from_le_bytes([req[1], req[2]]);
                    let end = u16::from_le_bytes([req[3], req[4]]);
                    let uuid = u16::from_le_bytes([req[5], req[6]]);
                    if uuid == 0x2803 {
                        let chars: [(u16, u8, u16, u16); 3] = [
                            (0x0002, 0x02, 0x0003, 0x2A00), // Device Name (Read)
                            (0x0007, 0x0C, 0x0008, 0xFF01), // BluFi RX (Write + WriteNoRsp)
                            (0x0009, 0x12, 0x000A, 0xFF02), // BluFi TX (Read + Notify)
                        ];
                        let mut rsp = vec![ATT_OP_READ_BY_TYPE_RSP, 7];
                        for (decl_h, props, val_h, cu) in chars {
                            if decl_h >= start && decl_h <= end {
                                rsp.extend_from_slice(&decl_h.to_le_bytes());
                                rsp.push(props);
                                rsp.extend_from_slice(&val_h.to_le_bytes());
                                rsp.extend_from_slice(&cu.to_le_bytes());
                            }
                        }
                        if rsp.len() == 2 {
                            let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                        } else {
                            let _ = send_att(raw_fd, &rsp);
                        }
                    } else if uuid == 0x2A00 && start <= 0x0003 && end >= 0x0003 {
                        let nb = creds.device_name.as_bytes();
                        let mut rsp = vec![ATT_OP_READ_BY_TYPE_RSP, (2 + nb.len()) as u8];
                        rsp.extend_from_slice(&0x0003u16.to_le_bytes());
                        rsp.extend_from_slice(nb);
                        let _ = send_att(raw_fd, &rsp);
                    } else {
                        let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                    }
                }

                // Descriptor discovery (CCCD 0x2902 at 0x000B).
                ATT_OP_FIND_INFO_REQ if req.len() >= 5 => {
                    let start = u16::from_le_bytes([req[1], req[2]]);
                    let end = u16::from_le_bytes([req[3], req[4]]);
                    if start <= 0x000B && end >= 0x000B {
                        let mut rsp = vec![ATT_OP_FIND_INFO_RSP, 0x01];
                        rsp.extend_from_slice(&0x000Bu16.to_le_bytes());
                        rsp.extend_from_slice(&0x2902u16.to_le_bytes());
                        let _ = send_att(raw_fd, &rsp);
                    } else {
                        let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                    }
                }

                ATT_OP_FIND_BY_TYPE_REQ if req.len() >= 7 => {
                    let start = u16::from_le_bytes([req[1], req[2]]);
                    let end = u16::from_le_bytes([req[3], req[4]]);
                    let ty = u16::from_le_bytes([req[5], req[6]]);
                    let val = if req.len() >= 9 {
                        u16::from_le_bytes([req[7], req[8]])
                    } else {
                        0
                    };
                    if ty == 0x2800 && val == 0xFFFF && start <= 0x0006 && end >= 0x0006 {
                        let mut rsp = vec![ATT_OP_FIND_BY_TYPE_RSP];
                        rsp.extend_from_slice(&0x0006u16.to_le_bytes());
                        rsp.extend_from_slice(&0x000Bu16.to_le_bytes());
                        let _ = send_att(raw_fd, &rsp);
                    } else {
                        let _ = send_att(raw_fd, &att_err(op, start, ATT_ERR_ATTR_NOT_FOUND));
                    }
                }

                ATT_OP_READ_REQ if req.len() >= 3 => {
                    let h = u16::from_le_bytes([req[1], req[2]]);
                    let val: Option<Vec<u8>> = match h {
                        0x0003 => Some(creds.device_name.as_bytes().to_vec()),
                        0x000A => Some(last_tx.clone()),
                        0x000B => Some(vec![if notify_enabled { 1 } else { 0 }, 0]),
                        _ => None,
                    };
                    if let Some(v) = val {
                        let mut rsp = vec![ATT_OP_READ_RSP];
                        rsp.extend_from_slice(&v);
                        let _ = send_att(raw_fd, &rsp);
                    } else {
                        let _ = send_att(raw_fd, &att_err(op, h, ATT_ERR_INVALID_HANDLE));
                    }
                }

                ATT_OP_READ_BLOB_REQ if req.len() >= 5 => {
                    let h = u16::from_le_bytes([req[1], req[2]]);
                    let off = u16::from_le_bytes([req[3], req[4]]) as usize;
                    let val = match h {
                        0x0003 => creds.device_name.as_bytes(),
                        0x000A => last_tx.as_slice(),
                        _ => &[],
                    };
                    if off >= val.len() {
                        let _ = send_att(raw_fd, &att_err(op, h, ATT_ERR_ATTR_NOT_FOUND));
                    } else {
                        let mut rsp = vec![ATT_OP_READ_BLOB_RSP];
                        rsp.extend_from_slice(&val[off..]);
                        let _ = send_att(raw_fd, &rsp);
                    }
                }

                ATT_OP_WRITE_REQ | ATT_OP_WRITE_CMD if req.len() >= 3 => {
                    let h = u16::from_le_bytes([req[1], req[2]]);
                    let val = &req[3..];
                    if op == ATT_OP_WRITE_REQ {
                        let _ = send_att(raw_fd, &[ATT_OP_WRITE_RSP]);
                    }
                    match h {
                        0x000B => {
                            notify_enabled = val.first().copied().unwrap_or(0) & 0x01 != 0;
                        }
                        0x0008 => {
                            let notifications = blufi
                                .handle_gatt_write(val, creds, controller, backend)
                                .await;
                            for pkt in notifications {
                                last_tx = pkt.clone();
                                if notify_enabled {
                                    let mut ntf = Vec::with_capacity(3 + pkt.len());
                                    ntf.push(ATT_OP_HANDLE_NOTIFY);
                                    ntf.extend_from_slice(&0x000Au16.to_le_bytes());
                                    ntf.extend_from_slice(&pkt);
                                    let _ = send_att(raw_fd, &ntf);
                                    tokio::time::sleep(Duration::from_millis(8)).await;
                                }
                            }
                        }
                        _ => {}
                    }
                }

                _ => {
                    let _ = send_att(raw_fd, &att_err(op, 0, ATT_ERR_REQ_NOT_SUPPORTED));
                }
            }
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_ble::run_mammotion_ble_peripheral;
