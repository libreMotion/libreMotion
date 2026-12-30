//! Strict verified TLS 1.2/1.3 client backed by system OpenSSL 3 via `dlopen`.
//! Zero external Cargo crates and zero extra rootfs bytes on NixOS (OpenSSL 3
//! and `nss-cacert` are already in the firmware closure).

use std::ffi::{c_char, c_int, c_long, c_void, CStr, CString};
use std::io;
use std::net::{TcpStream, ToSocketAddrs};
use std::path::Path;
use std::pin::Pin;
use std::sync::OnceLock;
use std::task::{Context, Poll};
use std::time::Duration;
use tokio::io::{AsyncRead, AsyncWrite, ReadBuf};

#[cfg(unix)]
use std::os::unix::io::AsRawFd;
#[cfg(unix)]
use tokio::io::unix::AsyncFd;

const RTLD_LAZY: c_int = 0x1;
const SSL_VERIFY_PEER: c_int = 0x01;
const SSL_CTRL_SET_TLSEXT_HOSTNAME: c_int = 55;
const TLSEXT_NAMETYPE_HOST_NAME: c_long = 0;
const SSL_CTRL_SET_MIN_PROTO_VERSION: c_int = 123;
const TLS1_2_VERSION: c_long = 0x0303;
const SSL_ERROR_WANT_READ: c_int = 2;
const SSL_ERROR_WANT_WRITE: c_int = 3;
const SSL_ERROR_ZERO_RETURN: c_int = 6;
const X509_V_OK: c_long = 0;

#[cfg_attr(target_os = "linux", link(name = "dl"))]
extern "C" {
    fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlerror() -> *const c_char;
}

type FnOpenSslInitSsl = unsafe extern "C" fn(u64, *const c_void) -> c_int;
type FnTlsClientMethod = unsafe extern "C" fn() -> *const c_void;
type FnSslCtxNew = unsafe extern "C" fn(*const c_void) -> *mut c_void;
type FnSslCtxFree = unsafe extern "C" fn(*mut c_void);
type FnSslCtxSetVerify = unsafe extern "C" fn(*mut c_void, c_int, *const c_void);
type FnSslCtxSetDefaultVerifyPaths = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnSslCtxLoadVerifyLocations =
    unsafe extern "C" fn(*mut c_void, *const c_char, *const c_char) -> c_int;
type FnSslCtxCtrl = unsafe extern "C" fn(*mut c_void, c_int, c_long, *mut c_void) -> c_long;
type FnSslNew = unsafe extern "C" fn(*mut c_void) -> *mut c_void;
type FnSslFree = unsafe extern "C" fn(*mut c_void);
type FnSslSetFd = unsafe extern "C" fn(*mut c_void, c_int) -> c_int;
type FnSslSet1Host = unsafe extern "C" fn(*mut c_void, *const c_char) -> c_int;
type FnSslCtrl = unsafe extern "C" fn(*mut c_void, c_int, c_long, *mut c_void) -> c_long;
type FnSslConnect = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnSslGetVerifyResult = unsafe extern "C" fn(*const c_void) -> c_long;
type FnSslRead = unsafe extern "C" fn(*mut c_void, *mut c_void, c_int) -> c_int;
type FnSslWrite = unsafe extern "C" fn(*mut c_void, *const c_void, c_int) -> c_int;
type FnSslShutdown = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnSslGetError = unsafe extern "C" fn(*const c_void, c_int) -> c_int;

struct OpenSslFns {
    tls_client_method: FnTlsClientMethod,
    ssl_ctx_new: FnSslCtxNew,
    ssl_ctx_free: FnSslCtxFree,
    ssl_ctx_set_verify: FnSslCtxSetVerify,
    ssl_ctx_set_default_verify_paths: FnSslCtxSetDefaultVerifyPaths,
    ssl_ctx_load_verify_locations: FnSslCtxLoadVerifyLocations,
    ssl_ctx_ctrl: FnSslCtxCtrl,
    ssl_new: FnSslNew,
    ssl_free: FnSslFree,
    ssl_set_fd: FnSslSetFd,
    ssl_set1_host: FnSslSet1Host,
    ssl_ctrl: FnSslCtrl,
    ssl_connect: FnSslConnect,
    ssl_get_verify_result: FnSslGetVerifyResult,
    ssl_read: FnSslRead,
    ssl_write: FnSslWrite,
    ssl_shutdown: FnSslShutdown,
    ssl_get_error: FnSslGetError,
}

unsafe impl Send for OpenSslFns {}
unsafe impl Sync for OpenSslFns {}

static OPENSSL: OnceLock<Result<OpenSslFns, String>> = OnceLock::new();

unsafe fn load_sym<T>(handle: *mut c_void, name: &str) -> Result<T, String> {
    let cname = CString::new(name).map_err(|e| e.to_string())?;
    let ptr = dlsym(handle, cname.as_ptr());
    if ptr.is_null() {
        let err = dlerror();
        let detail = if err.is_null() {
            "symbol not found".to_string()
        } else {
            CStr::from_ptr(err).to_string_lossy().into_owned()
        };
        return Err(format!("OpenSSL dlsym({}): {}", name, detail));
    }
    Ok(std::mem::transmute_copy(&ptr))
}

fn find_libssl_candidates() -> Vec<String> {
    let mut out = Vec::new();
    if let Ok(explicit) = std::env::var("LIBREMOTION_LIBSSL_PATH") {
        if !explicit.is_empty() {
            out.push(explicit);
        }
    }
    #[cfg(target_os = "linux")]
    {
        out.push("libssl.so.3".to_string());
        out.push("libssl.so".to_string());
    }
    #[cfg(target_os = "macos")]
    {
        out.push("/opt/homebrew/opt/openssl@3/lib/libssl.3.dylib".to_string());
        out.push("/usr/local/opt/openssl@3/lib/libssl.3.dylib".to_string());
    }
    if let Ok(entries) = std::fs::read_dir("/nix/store") {
        for entry in entries.flatten().take(4096) {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.contains("openssl-3") && !s.contains("-dev") && !s.contains("-man") {
                #[cfg(target_os = "linux")]
                let p = entry.path().join("lib/libssl.so.3");
                #[cfg(target_os = "macos")]
                let p = entry.path().join("lib/libssl.3.dylib");
                if p.exists() {
                    out.push(p.to_string_lossy().into_owned());
                }
            }
        }
    }
    out
}

fn load_openssl() -> Result<&'static OpenSslFns, String> {
    OPENSSL
        .get_or_init(|| unsafe {
            let mut handle: *mut c_void = std::ptr::null_mut();
            for cand in find_libssl_candidates() {
                if let Ok(c) = CString::new(cand.as_str()) {
                    let h = dlopen(c.as_ptr(), RTLD_LAZY);
                    if !h.is_null() {
                        handle = h;
                        break;
                    }
                }
            }
            if handle.is_null() {
                return Err("unable to dlopen OpenSSL 3 libssl".to_string());
            }

            if let Ok(init_ssl) = load_sym::<FnOpenSslInitSsl>(handle, "OPENSSL_init_ssl") {
                let _ = init_ssl(0, std::ptr::null());
            }

            Ok(OpenSslFns {
                tls_client_method: load_sym(handle, "TLS_client_method")?,
                ssl_ctx_new: load_sym(handle, "SSL_CTX_new")?,
                ssl_ctx_free: load_sym(handle, "SSL_CTX_free")?,
                ssl_ctx_set_verify: load_sym(handle, "SSL_CTX_set_verify")?,
                ssl_ctx_set_default_verify_paths: load_sym(
                    handle,
                    "SSL_CTX_set_default_verify_paths",
                )?,
                ssl_ctx_load_verify_locations: load_sym(handle, "SSL_CTX_load_verify_locations")?,
                ssl_ctx_ctrl: load_sym(handle, "SSL_CTX_ctrl")?,
                ssl_new: load_sym(handle, "SSL_new")?,
                ssl_free: load_sym(handle, "SSL_free")?,
                ssl_set_fd: load_sym(handle, "SSL_set_fd")?,
                ssl_set1_host: load_sym(handle, "SSL_set1_host")?,
                ssl_ctrl: load_sym(handle, "SSL_ctrl")?,
                ssl_connect: load_sym(handle, "SSL_connect")?,
                ssl_get_verify_result: load_sym(handle, "SSL_get_verify_result")?,
                ssl_read: load_sym(handle, "SSL_read")?,
                ssl_write: load_sym(handle, "SSL_write")?,
                ssl_shutdown: load_sym(handle, "SSL_shutdown")?,
                ssl_get_error: load_sym(handle, "SSL_get_error")?,
            })
        })
        .as_ref()
        .map_err(|e| e.clone())
}

struct SslCtxGuard {
    ptr: *mut c_void,
    fns: &'static OpenSslFns,
}

impl Drop for SslCtxGuard {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe { (self.fns.ssl_ctx_free)(self.ptr) };
        }
    }
}

struct SslGuard {
    ptr: *mut c_void,
    fns: &'static OpenSslFns,
}

// Single-owner SSL* used exclusively from one async task at a time.
unsafe impl Send for SslGuard {}

impl Drop for SslGuard {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe {
                let _ = (self.fns.ssl_shutdown)(self.ptr);
                (self.fns.ssl_free)(self.ptr);
            }
        }
    }
}

pub struct VerifiedTlsStream {
    // Field order matters: drop SSL* before closing the underlying TcpStream fd.
    ssl: SslGuard,
    io: AsyncFd<TcpStream>,
}

impl VerifiedTlsStream {
    pub async fn connect(host: &str, port: u16, ca_file: Option<&Path>) -> io::Result<Self> {
        let fns = load_openssl().map_err(|e| io::Error::new(io::ErrorKind::Other, e))?;

        let host_owned = host.to_string();
        let tcp = tokio::task::spawn_blocking(move || -> io::Result<TcpStream> {
            let addrs: Vec<_> = (host_owned.as_str(), port).to_socket_addrs()?.collect();
            let mut last_err = None;
            for addr in addrs {
                match TcpStream::connect_timeout(&addr, Duration::from_secs(10)) {
                    Ok(s) => return Ok(s),
                    Err(e) => last_err = Some(e),
                }
            }
            Err(last_err.unwrap_or_else(|| {
                io::Error::new(io::ErrorKind::AddrNotAvailable, "no resolved address")
            }))
        })
        .await
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))??;

        let _ = tcp.set_nodelay(true);
        tcp.set_nonblocking(true)?;
        // SAFETY: `tcp` is owned solely by `AsyncFd` and `SslGuard` is dropped before `io`.
        let async_fd = unsafe { AsyncFd::register(tcp) }?;

        let ssl = unsafe {
            let method = (fns.tls_client_method)();
            if method.is_null() {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "TLS_client_method returned null",
                ));
            }
            let ctx = SslCtxGuard {
                ptr: (fns.ssl_ctx_new)(method),
                fns,
            };
            if ctx.ptr.is_null() {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "SSL_CTX_new returned null",
                ));
            }

            (fns.ssl_ctx_set_verify)(ctx.ptr, SSL_VERIFY_PEER, std::ptr::null());
            let _ = (fns.ssl_ctx_ctrl)(
                ctx.ptr,
                SSL_CTRL_SET_MIN_PROTO_VERSION,
                TLS1_2_VERSION,
                std::ptr::null_mut(),
            );

            let mut loaded_ca = false;
            if let Some(path) = ca_file {
                let cpath = CString::new(path.to_string_lossy().as_bytes())
                    .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
                if (fns.ssl_ctx_load_verify_locations)(ctx.ptr, cpath.as_ptr(), std::ptr::null())
                    == 1
                {
                    loaded_ca = true;
                } else {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("failed to load CA bundle {}", path.display()),
                    ));
                }
            } else {
                for cand in [
                    "/etc/ssl/certs/ca-certificates.crt",
                    "/etc/ssl/cert.pem",
                    "/etc/pki/tls/certs/ca-bundle.crt",
                ] {
                    if Path::new(cand).exists() {
                        let cpath = CString::new(cand).unwrap();
                        if (fns.ssl_ctx_load_verify_locations)(
                            ctx.ptr,
                            cpath.as_ptr(),
                            std::ptr::null(),
                        ) == 1
                        {
                            loaded_ca = true;
                            break;
                        }
                    }
                }
                if !loaded_ca && (fns.ssl_ctx_set_default_verify_paths)(ctx.ptr) == 1 {
                    loaded_ca = true;
                }
            }

            if !loaded_ca {
                return Err(io::Error::new(
                    io::ErrorKind::NotFound,
                    "no system CA bundle available for strict TLS verification",
                ));
            }

            let ssl_ptr = (fns.ssl_new)(ctx.ptr);
            if ssl_ptr.is_null() {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "SSL_new returned null",
                ));
            }
            let ssl = SslGuard { ptr: ssl_ptr, fns };

            let chost =
                CString::new(host).map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
            if (fns.ssl_set1_host)(ssl.ptr, chost.as_ptr()) != 1 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "SSL_set1_host failed",
                ));
            }
            if (fns.ssl_ctrl)(
                ssl.ptr,
                SSL_CTRL_SET_TLSEXT_HOSTNAME,
                TLSEXT_NAMETYPE_HOST_NAME,
                chost.as_ptr() as *mut c_void,
            ) != 1
            {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "TLS SNI setup failed",
                ));
            }
            if (fns.ssl_set_fd)(ssl.ptr, async_fd.get_ref().as_raw_fd()) != 1 {
                return Err(io::Error::new(io::ErrorKind::Other, "SSL_set_fd failed"));
            }
            ssl
        };

        let mut stream = Self { ssl, io: async_fd };
        tokio::time::timeout(Duration::from_secs(12), stream.finish_handshake())
            .await
            .map_err(|_| io::Error::new(io::ErrorKind::TimedOut, "TLS handshake timeout"))??;
        Ok(stream)
    }

    async fn finish_handshake(&mut self) -> io::Result<()> {
        loop {
            let ret = unsafe { (self.ssl.fns.ssl_connect)(self.ssl.ptr) };
            if ret == 1 {
                let verify = unsafe { (self.ssl.fns.ssl_get_verify_result)(self.ssl.ptr) };
                if verify != X509_V_OK {
                    return Err(io::Error::new(
                        io::ErrorKind::PermissionDenied,
                        format!("TLS certificate verification failed (code {})", verify),
                    ));
                }
                return Ok(());
            }
            let err = unsafe { (self.ssl.fns.ssl_get_error)(self.ssl.ptr, ret) };
            match err {
                SSL_ERROR_WANT_READ => {
                    let mut guard = self.io.readable().await?;
                    guard.clear_ready();
                }
                SSL_ERROR_WANT_WRITE => {
                    let mut guard = self.io.writable().await?;
                    guard.clear_ready();
                }
                _ => {
                    let verify = unsafe { (self.ssl.fns.ssl_get_verify_result)(self.ssl.ptr) };
                    return Err(io::Error::new(
                        io::ErrorKind::ConnectionAborted,
                        format!("TLS connect failed (ssl_err={}, verify={})", err, verify),
                    ));
                }
            }
        }
    }
}

impl AsyncRead for VerifiedTlsStream {
    fn poll_read(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        let this = self.get_mut();
        let unfilled = buf.initialize_unfilled();
        if unfilled.is_empty() {
            return Poll::Ready(Ok(()));
        }
        let max_len = unfilled.len().min(i32::MAX as usize) as c_int;
        let ret = unsafe {
            (this.ssl.fns.ssl_read)(this.ssl.ptr, unfilled.as_mut_ptr() as *mut c_void, max_len)
        };
        if ret > 0 {
            buf.advance(ret as usize);
            return Poll::Ready(Ok(()));
        }
        let err = unsafe { (this.ssl.fns.ssl_get_error)(this.ssl.ptr, ret) };
        match err {
            SSL_ERROR_ZERO_RETURN => Poll::Ready(Ok(())),
            SSL_ERROR_WANT_READ => {
                match this.io.poll_read_ready(cx) {
                    Poll::Ready(Ok(mut guard)) => {
                        guard.clear_ready();
                        // Re-attempt read once or wake task cleanly.
                        cx.waker().wake_by_ref();
                        Poll::Pending
                    }
                    Poll::Ready(Err(e)) => Poll::Ready(Err(e)),
                    Poll::Pending => Poll::Pending,
                }
            }
            SSL_ERROR_WANT_WRITE => match this.io.poll_write_ready(cx) {
                Poll::Ready(Ok(mut guard)) => {
                    guard.clear_ready();
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
                Poll::Ready(Err(e)) => Poll::Ready(Err(e)),
                Poll::Pending => Poll::Pending,
            },
            _ => Poll::Ready(Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                format!("TLS read error {}", err),
            ))),
        }
    }
}

impl AsyncWrite for VerifiedTlsStream {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        let this = self.get_mut();
        if buf.is_empty() {
            return Poll::Ready(Ok(0));
        }
        let max_len = buf.len().min(i32::MAX as usize) as c_int;
        let ret = unsafe {
            (this.ssl.fns.ssl_write)(this.ssl.ptr, buf.as_ptr() as *const c_void, max_len)
        };
        if ret > 0 {
            return Poll::Ready(Ok(ret as usize));
        }
        let err = unsafe { (this.ssl.fns.ssl_get_error)(this.ssl.ptr, ret) };
        match err {
            SSL_ERROR_WANT_WRITE => match this.io.poll_write_ready(cx) {
                Poll::Ready(Ok(mut guard)) => {
                    guard.clear_ready();
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
                Poll::Ready(Err(e)) => Poll::Ready(Err(e)),
                Poll::Pending => Poll::Pending,
            },
            SSL_ERROR_WANT_READ => match this.io.poll_read_ready(cx) {
                Poll::Ready(Ok(mut guard)) => {
                    guard.clear_ready();
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
                Poll::Ready(Err(e)) => Poll::Ready(Err(e)),
                Poll::Pending => Poll::Pending,
            },
            _ => Poll::Ready(Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                format!("TLS write error {}", err),
            ))),
        }
    }

    fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Poll::Ready(Ok(()))
    }

    fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        let this = self.get_mut();
        let _ = unsafe { (this.ssl.fns.ssl_shutdown)(this.ssl.ptr) };
        Poll::Ready(Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::Command;

    #[tokio::test]
    async fn rejects_untrusted_self_signed_certificate() {
        if load_openssl().is_err() {
            return;
        }
        let dir = std::env::temp_dir().join(format!("lm-tls-test-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let cert = dir.join("cert.pem");
        let key = dir.join("key.pem");
        let gen = Command::new("openssl")
            .args([
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-keyout",
                key.to_str().unwrap(),
                "-out",
                cert.to_str().unwrap(),
                "-days",
                "1",
                "-nodes",
                "-subj",
                "/CN=127.0.0.1",
            ])
            .output();
        if !matches!(gen, Ok(ref o) if o.status.success()) {
            let _ = std::fs::remove_dir_all(&dir);
            return;
        }

        // Start a minimal openssl s_server on an ephemeral localhost port.
        let port = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let Ok(mut child) = Command::new("openssl")
            .args([
                "s_server",
                "-accept",
                &port.to_string(),
                "-cert",
                cert.to_str().unwrap(),
                "-key",
                key.to_str().unwrap(),
                "-quiet",
            ])
            .spawn()
        else {
            let _ = std::fs::remove_dir_all(&dir);
            return;
        };

        tokio::time::sleep(Duration::from_millis(250)).await;
        let res = VerifiedTlsStream::connect("127.0.0.1", port, None).await;
        let _ = child.kill();
        let _ = child.wait();
        let _ = std::fs::remove_dir_all(&dir);
        let err = match res {
            Ok(_) => panic!("self-signed certificate must be rejected"),
            Err(e) => e,
        };
        assert!(
            matches!(
                err.kind(),
                io::ErrorKind::ConnectionAborted | io::ErrorKind::PermissionDenied
            ),
            "expected TLS verification rejection, got: {:?}",
            err
        );
    }

    #[test]
    fn libcrypto_cbc_gcm16_ecdh_and_rsa_roundtrip() {
        let key = *b"0123456789ABCDEFGHIJKLMNOPQRSTUV";
        let iv = *b" !\"#$%&'()*+,-./";
        let aad = b"12345678";
        let msg = b"hello-libremotion-ble-v2-payload";

        let ct = openssl_aes_256_cbc_encrypt(&key, &iv, msg).expect("cbc encrypt");
        let pt = openssl_aes_256_cbc_decrypt(&key, &iv, &ct).expect("cbc decrypt");
        assert_eq!(pt, msg);

        let (gct, tag) = openssl_aes_256_gcm_encrypt(&key, &iv, aad, msg).expect("gcm encrypt");
        let gpt = openssl_aes_256_gcm_decrypt(&key, &iv, aad, &gct, &tag).expect("gcm decrypt");
        assert_eq!(gpt, msg);
        let mut bad_tag = tag;
        bad_tag[0] ^= 0x01;
        assert!(openssl_aes_256_gcm_decrypt(&key, &iv, aad, &gct, &bad_tag).is_err());

        let app_kp = OpenSslP256Key::generate().expect("gen app p256");
        let app_pub = app_kp.public_compressed().expect("app pub");
        let (dev_pub, dev_secret) = openssl_p256_ecdh_derive(&app_pub).expect("dev ecdh");
        let app_secret = app_kp.compute_shared(&dev_pub).expect("app ecdh");
        assert_eq!(app_secret, dev_secret);

        let dir = std::env::temp_dir().join(format!("lm-rsa-test-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let priv_pem = dir.join("rsa_priv.pem");
        let pub_pem = dir.join("rsa_pub.pem");
        let challenge = dir.join("challenge.txt");
        let enc_out = dir.join("challenge.enc");
        std::fs::write(&challenge, b"nonce-123456").unwrap();
        let ok_gen = Command::new("openssl")
            .args([
                "genpkey",
                "-algorithm",
                "RSA",
                "-pkeyopt",
                "rsa_keygen_bits:1024",
                "-out",
                priv_pem.to_str().unwrap(),
            ])
            .status()
            .is_ok_and(|s| s.success());
        if ok_gen {
            let ok_pub = Command::new("openssl")
                .args([
                    "pkey",
                    "-in",
                    priv_pem.to_str().unwrap(),
                    "-pubout",
                    "-out",
                    pub_pem.to_str().unwrap(),
                ])
                .status()
                .is_ok_and(|s| s.success());
            let ok_enc = ok_pub
                && Command::new("openssl")
                    .args([
                        "pkeyutl",
                        "-encrypt",
                        "-pubin",
                        "-inkey",
                        pub_pem.to_str().unwrap(),
                        "-pkeyopt",
                        "rsa_padding_mode:pkcs1",
                        "-in",
                        challenge.to_str().unwrap(),
                        "-out",
                        enc_out.to_str().unwrap(),
                    ])
                    .status()
                    .is_ok_and(|s| s.success());
            if ok_enc {
                let pem_bytes = std::fs::read(&priv_pem).unwrap();
                let ct_bytes = std::fs::read(&enc_out).unwrap();
                let dec = openssl_rsa_pkcs1_private_decrypt(&pem_bytes, &ct_bytes)
                    .expect("rsa decrypt");
                assert_eq!(dec, b"nonce-123456");
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}

// ---------- OpenSSL 3 libcrypto helpers (BLE v2 ECDH + AES-256-CBC/GCM + RSA) ----------

const NID_X9_62_PRIME256V1: c_int = 415;
const POINT_CONVERSION_COMPRESSED: c_int = 2;
const EVP_CTRL_GCM_SET_IVLEN: c_int = 0x9;
const EVP_CTRL_GCM_GET_TAG: c_int = 0x10;
const EVP_CTRL_GCM_SET_TAG: c_int = 0x11;
const EVP_PKEY_RSA: c_int = 6;
const EVP_PKEY_CTRL_RSA_PADDING: c_int = 0x1001;
const RSA_PKCS1_PADDING: c_int = 1;

type FnEvpCipherCtxNew = unsafe extern "C" fn() -> *mut c_void;
type FnEvpCipherCtxFree = unsafe extern "C" fn(*mut c_void);
type FnEvpCipherCtxCtrl = unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void) -> c_int;
type FnEvpCipherMethod = unsafe extern "C" fn() -> *const c_void;
type FnEvpCipherInitEx =
    unsafe extern "C" fn(*mut c_void, *const c_void, *mut c_void, *const u8, *const u8) -> c_int;
type FnEvpCipherUpdate =
    unsafe extern "C" fn(*mut c_void, *mut u8, *mut c_int, *const u8, c_int) -> c_int;
type FnEvpCipherFinalEx = unsafe extern "C" fn(*mut c_void, *mut u8, *mut c_int) -> c_int;

type FnEcKeyNewByCurveName = unsafe extern "C" fn(c_int) -> *mut c_void;
type FnEcKeyFree = unsafe extern "C" fn(*mut c_void);
type FnEcKeyGenerateKey = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnEcKeyGet0Group = unsafe extern "C" fn(*const c_void) -> *const c_void;
type FnEcKeyGet0PublicKey = unsafe extern "C" fn(*const c_void) -> *const c_void;
type FnEcPointNew = unsafe extern "C" fn(*const c_void) -> *mut c_void;
type FnEcPointFree = unsafe extern "C" fn(*mut c_void);
type FnEcPointPoint2Oct =
    unsafe extern "C" fn(*const c_void, *const c_void, c_int, *mut u8, usize, *mut c_void) -> usize;
type FnEcPointOct2Point =
    unsafe extern "C" fn(*const c_void, *mut c_void, *const u8, usize, *mut c_void) -> c_int;
type FnEcdhComputeKey =
    unsafe extern "C" fn(*mut c_void, usize, *const c_void, *const c_void, *const c_void) -> c_int;

type FnBioNewMemBuf = unsafe extern "C" fn(*const c_void, c_int) -> *mut c_void;
type FnBioFree = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnPemReadBioPrivateKey =
    unsafe extern "C" fn(*mut c_void, *mut *mut c_void, *const c_void, *mut c_void) -> *mut c_void;
type FnEvpPkeyFree = unsafe extern "C" fn(*mut c_void);
type FnEvpPkeyCtxNew = unsafe extern "C" fn(*mut c_void, *mut c_void) -> *mut c_void;
type FnEvpPkeyCtxFree = unsafe extern "C" fn(*mut c_void);
type FnEvpPkeyDecryptInit = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnEvpPkeyCtxCtrl =
    unsafe extern "C" fn(*mut c_void, c_int, c_int, c_int, c_int, *mut c_void) -> c_int;
type FnEvpPkeyDecrypt =
    unsafe extern "C" fn(*mut c_void, *mut u8, *mut usize, *const u8, usize) -> c_int;

struct OpenSslCryptoFns {
    evp_cipher_ctx_new: FnEvpCipherCtxNew,
    evp_cipher_ctx_free: FnEvpCipherCtxFree,
    evp_cipher_ctx_ctrl: FnEvpCipherCtxCtrl,
    evp_aes_256_cbc: FnEvpCipherMethod,
    evp_aes_256_gcm: FnEvpCipherMethod,
    evp_encrypt_init_ex: FnEvpCipherInitEx,
    evp_encrypt_update: FnEvpCipherUpdate,
    evp_encrypt_final_ex: FnEvpCipherFinalEx,
    evp_decrypt_init_ex: FnEvpCipherInitEx,
    evp_decrypt_update: FnEvpCipherUpdate,
    evp_decrypt_final_ex: FnEvpCipherFinalEx,
    ec_key_new_by_curve_name: FnEcKeyNewByCurveName,
    ec_key_free: FnEcKeyFree,
    ec_key_generate_key: FnEcKeyGenerateKey,
    ec_key_get0_group: FnEcKeyGet0Group,
    ec_key_get0_public_key: FnEcKeyGet0PublicKey,
    ec_point_new: FnEcPointNew,
    ec_point_free: FnEcPointFree,
    ec_point_point2oct: FnEcPointPoint2Oct,
    ec_point_oct2point: FnEcPointOct2Point,
    ecdh_compute_key: FnEcdhComputeKey,
    bio_new_mem_buf: FnBioNewMemBuf,
    bio_free: FnBioFree,
    pem_read_bio_private_key: FnPemReadBioPrivateKey,
    evp_pkey_free: FnEvpPkeyFree,
    evp_pkey_ctx_new: FnEvpPkeyCtxNew,
    evp_pkey_ctx_free: FnEvpPkeyCtxFree,
    evp_pkey_decrypt_init: FnEvpPkeyDecryptInit,
    evp_pkey_ctx_ctrl: FnEvpPkeyCtxCtrl,
    evp_pkey_decrypt: FnEvpPkeyDecrypt,
}

unsafe impl Send for OpenSslCryptoFns {}
unsafe impl Sync for OpenSslCryptoFns {}

static LIBCRYPTO: OnceLock<Result<OpenSslCryptoFns, String>> = OnceLock::new();

fn find_libcrypto_candidates() -> Vec<String> {
    let mut out = Vec::new();
    if let Ok(explicit) = std::env::var("LIBREMOTION_LIBCRYPTO_PATH") {
        if !explicit.is_empty() {
            out.push(explicit);
        }
    }
    #[cfg(target_os = "linux")]
    {
        out.push("libcrypto.so.3".to_string());
        out.push("libcrypto.so".to_string());
    }
    #[cfg(target_os = "macos")]
    {
        out.push("/opt/homebrew/opt/openssl@3/lib/libcrypto.3.dylib".to_string());
        out.push("/usr/local/opt/openssl@3/lib/libcrypto.3.dylib".to_string());
    }
    if let Ok(entries) = std::fs::read_dir("/nix/store") {
        for entry in entries.flatten().take(4096) {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.contains("openssl-3") && !s.contains("-dev") && !s.contains("-man") {
                #[cfg(target_os = "linux")]
                let p = entry.path().join("lib/libcrypto.so.3");
                #[cfg(target_os = "macos")]
                let p = entry.path().join("lib/libcrypto.3.dylib");
                if p.exists() {
                    out.push(p.to_string_lossy().into_owned());
                }
            }
        }
    }
    out
}

fn load_libcrypto() -> Result<&'static OpenSslCryptoFns, String> {
    LIBCRYPTO
        .get_or_init(|| unsafe {
            let mut handle: *mut c_void = std::ptr::null_mut();
            for cand in find_libcrypto_candidates() {
                if let Ok(c) = CString::new(cand.as_str()) {
                    let h = dlopen(c.as_ptr(), RTLD_LAZY);
                    if !h.is_null() {
                        handle = h;
                        break;
                    }
                }
            }
            if handle.is_null() {
                return Err("unable to dlopen OpenSSL 3 libcrypto".to_string());
            }
            Ok(OpenSslCryptoFns {
                evp_cipher_ctx_new: load_sym(handle, "EVP_CIPHER_CTX_new")?,
                evp_cipher_ctx_free: load_sym(handle, "EVP_CIPHER_CTX_free")?,
                evp_cipher_ctx_ctrl: load_sym(handle, "EVP_CIPHER_CTX_ctrl")?,
                evp_aes_256_cbc: load_sym(handle, "EVP_aes_256_cbc")?,
                evp_aes_256_gcm: load_sym(handle, "EVP_aes_256_gcm")?,
                evp_encrypt_init_ex: load_sym(handle, "EVP_EncryptInit_ex")?,
                evp_encrypt_update: load_sym(handle, "EVP_EncryptUpdate")?,
                evp_encrypt_final_ex: load_sym(handle, "EVP_EncryptFinal_ex")?,
                evp_decrypt_init_ex: load_sym(handle, "EVP_DecryptInit_ex")?,
                evp_decrypt_update: load_sym(handle, "EVP_DecryptUpdate")?,
                evp_decrypt_final_ex: load_sym(handle, "EVP_DecryptFinal_ex")?,
                ec_key_new_by_curve_name: load_sym(handle, "EC_KEY_new_by_curve_name")?,
                ec_key_free: load_sym(handle, "EC_KEY_free")?,
                ec_key_generate_key: load_sym(handle, "EC_KEY_generate_key")?,
                ec_key_get0_group: load_sym(handle, "EC_KEY_get0_group")?,
                ec_key_get0_public_key: load_sym(handle, "EC_KEY_get0_public_key")?,
                ec_point_new: load_sym(handle, "EC_POINT_new")?,
                ec_point_free: load_sym(handle, "EC_POINT_free")?,
                ec_point_point2oct: load_sym(handle, "EC_POINT_point2oct")?,
                ec_point_oct2point: load_sym(handle, "EC_POINT_oct2point")?,
                ecdh_compute_key: load_sym(handle, "ECDH_compute_key")?,
                bio_new_mem_buf: load_sym(handle, "BIO_new_mem_buf")?,
                bio_free: load_sym(handle, "BIO_free")?,
                pem_read_bio_private_key: load_sym(handle, "PEM_read_bio_PrivateKey")?,
                evp_pkey_free: load_sym(handle, "EVP_PKEY_free")?,
                evp_pkey_ctx_new: load_sym(handle, "EVP_PKEY_CTX_new")?,
                evp_pkey_ctx_free: load_sym(handle, "EVP_PKEY_CTX_free")?,
                evp_pkey_decrypt_init: load_sym(handle, "EVP_PKEY_decrypt_init")?,
                evp_pkey_ctx_ctrl: load_sym(handle, "EVP_PKEY_CTX_ctrl")?,
                evp_pkey_decrypt: load_sym(handle, "EVP_PKEY_decrypt")?,
            })
        })
        .as_ref()
        .map_err(|e| e.clone())
}

struct CipherCtxGuard(*mut c_void, &'static OpenSslCryptoFns);
impl Drop for CipherCtxGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { (self.1.evp_cipher_ctx_free)(self.0) };
        }
    }
}

pub fn openssl_aes_256_cbc_encrypt(
    key: &[u8; 32],
    iv: &[u8; 16],
    plaintext: &[u8],
) -> Result<Vec<u8>, String> {
    let f = load_libcrypto()?;
    unsafe {
        let ctx = CipherCtxGuard((f.evp_cipher_ctx_new)(), f);
        if ctx.0.is_null() {
            return Err("EVP_CIPHER_CTX_new failed".to_string());
        }
        if (f.evp_encrypt_init_ex)(
            ctx.0,
            (f.evp_aes_256_cbc)(),
            std::ptr::null_mut(),
            key.as_ptr(),
            iv.as_ptr(),
        ) != 1
        {
            return Err("EVP_EncryptInit_ex(aes-256-cbc) failed".to_string());
        }
        let mut out = vec![0u8; plaintext.len() + 32];
        let mut len1 = 0 as c_int;
        if (f.evp_encrypt_update)(
            ctx.0,
            out.as_mut_ptr(),
            &mut len1,
            plaintext.as_ptr(),
            plaintext.len() as c_int,
        ) != 1
        {
            return Err("EVP_EncryptUpdate(aes-256-cbc) failed".to_string());
        }
        let mut len2 = 0 as c_int;
        if (f.evp_encrypt_final_ex)(ctx.0, out.as_mut_ptr().add(len1 as usize), &mut len2) != 1 {
            return Err("EVP_EncryptFinal_ex(aes-256-cbc) failed".to_string());
        }
        out.truncate((len1 + len2) as usize);
        Ok(out)
    }
}

pub fn openssl_aes_256_cbc_decrypt(
    key: &[u8; 32],
    iv: &[u8; 16],
    ciphertext: &[u8],
) -> Result<Vec<u8>, String> {
    let f = load_libcrypto()?;
    unsafe {
        let ctx = CipherCtxGuard((f.evp_cipher_ctx_new)(), f);
        if ctx.0.is_null() {
            return Err("EVP_CIPHER_CTX_new failed".to_string());
        }
        if (f.evp_decrypt_init_ex)(
            ctx.0,
            (f.evp_aes_256_cbc)(),
            std::ptr::null_mut(),
            key.as_ptr(),
            iv.as_ptr(),
        ) != 1
        {
            return Err("EVP_DecryptInit_ex(aes-256-cbc) failed".to_string());
        }
        let mut out = vec![0u8; ciphertext.len() + 32];
        let mut len1 = 0 as c_int;
        if (f.evp_decrypt_update)(
            ctx.0,
            out.as_mut_ptr(),
            &mut len1,
            ciphertext.as_ptr(),
            ciphertext.len() as c_int,
        ) != 1
        {
            return Err("EVP_DecryptUpdate(aes-256-cbc) failed".to_string());
        }
        let mut len2 = 0 as c_int;
        if (f.evp_decrypt_final_ex)(ctx.0, out.as_mut_ptr().add(len1 as usize), &mut len2) != 1 {
            return Err("EVP_DecryptFinal_ex(aes-256-cbc) failed".to_string());
        }
        out.truncate((len1 + len2) as usize);
        Ok(out)
    }
}

/// AES-256-GCM with explicit 16-byte IV (`EVP_CTRL_GCM_SET_IVLEN = 16`), matching `system_io`.
pub fn openssl_aes_256_gcm_encrypt(
    key: &[u8; 32],
    iv: &[u8; 16],
    aad: &[u8],
    plaintext: &[u8],
) -> Result<(Vec<u8>, [u8; 16]), String> {
    let f = load_libcrypto()?;
    unsafe {
        let ctx = CipherCtxGuard((f.evp_cipher_ctx_new)(), f);
        if ctx.0.is_null() {
            return Err("EVP_CIPHER_CTX_new failed".to_string());
        }
        if (f.evp_encrypt_init_ex)(
            ctx.0,
            (f.evp_aes_256_gcm)(),
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null(),
        ) != 1
        {
            return Err("EVP_EncryptInit_ex(gcm) failed".to_string());
        }
        if (f.evp_cipher_ctx_ctrl)(ctx.0, EVP_CTRL_GCM_SET_IVLEN, iv.len() as c_int, std::ptr::null_mut())
            != 1
        {
            return Err("EVP_CTRL_GCM_SET_IVLEN failed".to_string());
        }
        if (f.evp_encrypt_init_ex)(
            ctx.0,
            std::ptr::null(),
            std::ptr::null_mut(),
            key.as_ptr(),
            iv.as_ptr(),
        ) != 1
        {
            return Err("EVP_EncryptInit_ex(gcm key/iv) failed".to_string());
        }
        let mut dummy = 0 as c_int;
        if !aad.is_empty()
            && (f.evp_encrypt_update)(
                ctx.0,
                std::ptr::null_mut(),
                &mut dummy,
                aad.as_ptr(),
                aad.len() as c_int,
            ) != 1
        {
            return Err("EVP_EncryptUpdate(gcm aad) failed".to_string());
        }
        let mut out = vec![0u8; plaintext.len() + 16];
        let mut len1 = 0 as c_int;
        if !plaintext.is_empty()
            && (f.evp_encrypt_update)(
                ctx.0,
                out.as_mut_ptr(),
                &mut len1,
                plaintext.as_ptr(),
                plaintext.len() as c_int,
            ) != 1
        {
            return Err("EVP_EncryptUpdate(gcm ct) failed".to_string());
        }
        let mut len2 = 0 as c_int;
        if (f.evp_encrypt_final_ex)(ctx.0, out.as_mut_ptr().add(len1 as usize), &mut len2) != 1 {
            return Err("EVP_EncryptFinal_ex(gcm) failed".to_string());
        }
        out.truncate((len1 + len2) as usize);
        let mut tag = [0u8; 16];
        if (f.evp_cipher_ctx_ctrl)(
            ctx.0,
            EVP_CTRL_GCM_GET_TAG,
            16,
            tag.as_mut_ptr() as *mut c_void,
        ) != 1
        {
            return Err("EVP_CTRL_GCM_GET_TAG failed".to_string());
        }
        Ok((out, tag))
    }
}

/// AES-256-GCM decrypt with explicit 16-byte IV (`EVP_CTRL_GCM_SET_IVLEN = 16`), matching `system_io`.
pub fn openssl_aes_256_gcm_decrypt(
    key: &[u8; 32],
    iv: &[u8; 16],
    aad: &[u8],
    ciphertext: &[u8],
    tag: &[u8; 16],
) -> Result<Vec<u8>, String> {
    let f = load_libcrypto()?;
    unsafe {
        let ctx = CipherCtxGuard((f.evp_cipher_ctx_new)(), f);
        if ctx.0.is_null() {
            return Err("EVP_CIPHER_CTX_new failed".to_string());
        }
        if (f.evp_decrypt_init_ex)(
            ctx.0,
            (f.evp_aes_256_gcm)(),
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null(),
        ) != 1
        {
            return Err("EVP_DecryptInit_ex(gcm) failed".to_string());
        }
        if (f.evp_cipher_ctx_ctrl)(ctx.0, EVP_CTRL_GCM_SET_IVLEN, iv.len() as c_int, std::ptr::null_mut())
            != 1
        {
            return Err("EVP_CTRL_GCM_SET_IVLEN failed".to_string());
        }
        if (f.evp_decrypt_init_ex)(
            ctx.0,
            std::ptr::null(),
            std::ptr::null_mut(),
            key.as_ptr(),
            iv.as_ptr(),
        ) != 1
        {
            return Err("EVP_DecryptInit_ex(gcm key/iv) failed".to_string());
        }
        let mut dummy = 0 as c_int;
        if !aad.is_empty()
            && (f.evp_decrypt_update)(
                ctx.0,
                std::ptr::null_mut(),
                &mut dummy,
                aad.as_ptr(),
                aad.len() as c_int,
            ) != 1
        {
            return Err("EVP_DecryptUpdate(gcm aad) failed".to_string());
        }
        let mut out = vec![0u8; ciphertext.len() + 16];
        let mut len1 = 0 as c_int;
        if !ciphertext.is_empty()
            && (f.evp_decrypt_update)(
                ctx.0,
                out.as_mut_ptr(),
                &mut len1,
                ciphertext.as_ptr(),
                ciphertext.len() as c_int,
            ) != 1
        {
            return Err("EVP_DecryptUpdate(gcm pt) failed".to_string());
        }
        let mut tag_copy = *tag;
        if (f.evp_cipher_ctx_ctrl)(
            ctx.0,
            EVP_CTRL_GCM_SET_TAG,
            16,
            tag_copy.as_mut_ptr() as *mut c_void,
        ) != 1
        {
            return Err("EVP_CTRL_GCM_SET_TAG failed".to_string());
        }
        let mut len2 = 0 as c_int;
        if (f.evp_decrypt_final_ex)(ctx.0, out.as_mut_ptr().add(len1 as usize), &mut len2) <= 0 {
            return Err("AES-256-GCM authentication tag verification failed".to_string());
        }
        out.truncate((len1 + len2) as usize);
        Ok(out)
    }
}

pub struct OpenSslP256Key {
    ptr: *mut c_void,
    f: &'static OpenSslCryptoFns,
}

impl Drop for OpenSslP256Key {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe { (self.f.ec_key_free)(self.ptr) };
        }
    }
}

impl OpenSslP256Key {
    pub fn generate() -> Result<Self, String> {
        let f = load_libcrypto()?;
        unsafe {
            let key = (f.ec_key_new_by_curve_name)(NID_X9_62_PRIME256V1);
            if key.is_null() {
                return Err("EC_KEY_new_by_curve_name(P-256) failed".to_string());
            }
            let guard = Self { ptr: key, f };
            if (f.ec_key_generate_key)(guard.ptr) != 1 {
                return Err("EC_KEY_generate_key failed".to_string());
            }
            Ok(guard)
        }
    }

    pub fn public_compressed(&self) -> Result<[u8; 33], String> {
        unsafe {
            let group = (self.f.ec_key_get0_group)(self.ptr);
            let pub_pt = (self.f.ec_key_get0_public_key)(self.ptr);
            if group.is_null() || pub_pt.is_null() {
                return Err("missing P-256 group or public point".to_string());
            }
            let mut out = [0u8; 33];
            let n = (self.f.ec_point_point2oct)(
                group,
                pub_pt,
                POINT_CONVERSION_COMPRESSED,
                out.as_mut_ptr(),
                out.len(),
                std::ptr::null_mut(),
            );
            if n != 33 {
                return Err(format!("expected 33-byte compressed P-256 key, got {}", n));
            }
            Ok(out)
        }
    }

    pub fn compute_shared(&self, peer_compressed_pub: &[u8]) -> Result<[u8; 32], String> {
        if peer_compressed_pub.len() != 33 {
            return Err(format!(
                "expected 33-byte compressed peer P-256 key, got {}",
                peer_compressed_pub.len()
            ));
        }
        unsafe {
            let group = (self.f.ec_key_get0_group)(self.ptr);
            if group.is_null() {
                return Err("EC_KEY_get0_group returned null".to_string());
            }
            let peer_pt = (self.f.ec_point_new)(group);
            if peer_pt.is_null() {
                return Err("EC_POINT_new failed".to_string());
            }
            let ok = (self.f.ec_point_oct2point)(
                group,
                peer_pt,
                peer_compressed_pub.as_ptr(),
                peer_compressed_pub.len(),
                std::ptr::null_mut(),
            );
            if ok != 1 {
                (self.f.ec_point_free)(peer_pt);
                return Err("EC_POINT_oct2point failed".to_string());
            }
            let mut secret = [0u8; 32];
            let n = (self.f.ecdh_compute_key)(
                secret.as_mut_ptr() as *mut c_void,
                secret.len(),
                peer_pt,
                self.ptr,
                std::ptr::null(),
            );
            (self.f.ec_point_free)(peer_pt);
            if n != 32 {
                return Err(format!("ECDH_compute_key returned {}", n));
            }
            Ok(secret)
        }
    }
}

/// Generate an ephemeral P-256 keypair and derive the 32-byte raw ECDH secret.
pub fn openssl_p256_ecdh_derive(peer_compressed_pub: &[u8]) -> Result<([u8; 33], [u8; 32]), String> {
    let kp = OpenSslP256Key::generate()?;
    let own_pub = kp.public_compressed()?;
    let secret = kp.compute_shared(peer_compressed_pub)?;
    Ok((own_pub, secret))
}

/// Decrypt an RSA PKCS#1 v1.5 ciphertext using a PEM private key (OpenSSL 3 EVP API).
pub fn openssl_rsa_pkcs1_private_decrypt(
    pem_bytes: &[u8],
    ciphertext: &[u8],
) -> Result<Vec<u8>, String> {
    let f = load_libcrypto()?;
    unsafe {
        let bio = (f.bio_new_mem_buf)(pem_bytes.as_ptr() as *const c_void, pem_bytes.len() as c_int);
        if bio.is_null() {
            return Err("BIO_new_mem_buf failed".to_string());
        }
        let pkey = (f.pem_read_bio_private_key)(
            bio,
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null_mut(),
        );
        let _ = (f.bio_free)(bio);
        if pkey.is_null() {
            return Err("PEM_read_bio_PrivateKey failed".to_string());
        }
        let ctx = (f.evp_pkey_ctx_new)(pkey, std::ptr::null_mut());
        if ctx.is_null() {
            (f.evp_pkey_free)(pkey);
            return Err("EVP_PKEY_CTX_new failed".to_string());
        }
        let res = (|| {
            if (f.evp_pkey_decrypt_init)(ctx) <= 0 {
                return Err("EVP_PKEY_decrypt_init failed".to_string());
            }
            if (f.evp_pkey_ctx_ctrl)(
                ctx,
                EVP_PKEY_RSA,
                -1,
                EVP_PKEY_CTRL_RSA_PADDING,
                RSA_PKCS1_PADDING,
                std::ptr::null_mut(),
            ) <= 0
            {
                return Err("EVP_PKEY_CTX_ctrl(RSA_PKCS1_PADDING) failed".to_string());
            }
            let mut out_len = 0usize;
            if (f.evp_pkey_decrypt)(
                ctx,
                std::ptr::null_mut(),
                &mut out_len,
                ciphertext.as_ptr(),
                ciphertext.len(),
            ) <= 0
            {
                return Err("EVP_PKEY_decrypt(size) failed".to_string());
            }
            let mut out = vec![0u8; out_len];
            if (f.evp_pkey_decrypt)(
                ctx,
                out.as_mut_ptr(),
                &mut out_len,
                ciphertext.as_ptr(),
                ciphertext.len(),
            ) <= 0
            {
                return Err("EVP_PKEY_decrypt failed".to_string());
            }
            out.truncate(out_len);
            Ok(out)
        })();
        (f.evp_pkey_ctx_free)(ctx);
        (f.evp_pkey_free)(pkey);
        res
    }
}
