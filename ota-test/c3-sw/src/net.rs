//! WiFi station (credentials from `secrets.rs`), DHCP, and a TCP server on [TCP_PORT] that
//! serves one client at a time (the newest) exactly like the USB serial: the same COBS frames both ways.
//! No authentication yet.

use core::{
    fmt::Write as _,
    net::Ipv4Addr,
    sync::atomic::{AtomicU32, Ordering},
};

use embassy_executor::Spawner;
use embassy_futures::select::select3;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_net::{tcp::TcpSocket, Runner, Stack, StackResources};
use embassy_time::{with_timeout, Duration, Timer};
use embedded_io_async::Write;
use esp_radio::wifi::{
    scan::ScanConfig,
    sta::{ScanMethod, StationConfig},
    AuthenticationMethodConfig, Config, ConnectionError, ControllerConfig, Interface, Ssid,
    WifiController,
};
use fw_ota::StrBuf;
use static_cell::StaticCell;

use crate::{
    links::{Link, TCP_OUT},
    secrets, Shared,
};

pub const TCP_PORT: u16 = 3333;
const HOSTNAME: &str = "ota-c3";
/// WiFi TX power limit in 0.25 dBm: 15 dBm. esp-radio's default is 5 dBm, too weak for an AP
/// a room away (ARP and TCP segments got lost at -84 dBm RSSI). esp-radio warns that above
/// ~16 dBm some boards fail to authenticate.
const TX_POWER: i8 = 60;

/// The DHCP address (0 = none), for `Info`.
static IPV4: AtomicU32 = AtomicU32::new(0);

/// Appends the WiFi state to `s`.
pub fn describe<const N: usize>(s: &mut StrBuf<N>) {
    match IPV4.load(Ordering::Relaxed) {
        0 => {
            let _ = write!(s, "wifi down");
        }
        ip => {
            let _ = write!(s, "wifi {}:{TCP_PORT}", Ipv4Addr::from_bits(ip));
        }
    }
}

pub fn start(
    spawner: &Spawner,
    wifi: esp_hal::peripherals::WIFI<'static>,
    seed: u64,
    shared: &'static Shared,
) {
    let station = Interface::station();
    let config = ControllerConfig::default().with_initial_config(station_config(default_ssid(), None));
    let mut controller = WifiController::new(wifi, config).expect("WiFi init");
    controller.set_max_tx_power(TX_POWER).expect("WiFi TX power");

    let mut dhcp = embassy_net::DhcpConfig::default();
    dhcp.hostname = Some(HOSTNAME.try_into().unwrap());
    static RESOURCES: StaticCell<StackResources<4>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        station,
        embassy_net::Config::dhcpv4(dhcp),
        RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(connection(controller, shared).expect("wifi task"));
    spawner.spawn(net_task(runner).expect("net task"));
    for _ in 0..2 {
        spawner.spawn(tcp_server(stack, shared).expect("tcp task"));
    }
}

/// Keeps the station connected.
#[embassy_executor::task]
async fn connection(mut controller: WifiController<'static>, shared: &'static Shared) {
    loop {
        if !secrets::WIFI_SSID_CONTAINS.is_empty() {
            pick_strongest_ap(&mut controller, shared).await;
        }
        match controller.connect_async().await {
            Ok(info) => {
                let mut s = StrBuf::<96>::new();
                let b = info.bssid;
                let _ = write!(
                    s,
                    "c3: wifi joined ..{:02x}{:02x}{:02x} ch {} rssi {}",
                    b[3],
                    b[4],
                    b[5],
                    info.channel,
                    controller.rssi().unwrap_or(0)
                );
                shared.host.notify_all(s.as_str()).await;
                let info = controller.wait_for_disconnect_async().await;
                IPV4.store(0, Ordering::Relaxed);
                let mut s = StrBuf::<96>::new();
                let _ = write!(s, "c3: wifi disconnected");
                if let Ok(info) = info {
                    let _ = write!(s, ": {:?}", info.reason);
                }
                shared.host.notify_all(s.as_str()).await;
            }
            Err(e) => {
                let mut s = StrBuf::<96>::new();
                match e {
                    ConnectionError::Failed(info) => {
                        let _ = write!(s, "c3: wifi connect failed: {:?}, rssi {}", info.reason, info.rssi);
                    }
                    e => {
                        let _ = write!(s, "c3: wifi connect failed: {e:?}");
                    }
                }
                shared.host.notify_all(s.as_str()).await;
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    }
}

fn station_config(ssid: Ssid, bssid: Option<[u8; 6]>) -> Config {
    let mut sta = StationConfig::default()
        // All channels, then the strongest AP with this SSID (Fast takes the first heard).
        .with_scan_method(ScanMethod::AllChannels)
        .with_ssid(ssid)
        .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
            secrets::WIFI_PASSWORD.try_into().expect("WIFI_PASSWORD too long"),
        ));
    if let Some(b) = bssid {
        sta = sta.with_bssid(b);
    }
    Config::Station(sta)
}

/// Scans, and configures the station for the strongest AP whose SSID contains
/// `secrets::WIFI_SSID_CONTAINS` (falls back to `secrets::WIFI_SSID` if there is none).
async fn pick_strongest_ap(controller: &mut WifiController<'static>, shared: &'static Shared) {
    let best = match controller.scan_async(&ScanConfig::default()).await {
        Ok(aps) => aps
            .into_iter()
            .filter(|ap| ap.ssid.as_str().contains(secrets::WIFI_SSID_CONTAINS))
            .max_by_key(|ap| ap.signal_strength),
        Err(_) => None,
    };
    let config = match &best {
        Some(ap) => {
            let mut s = StrBuf::<96>::new();
            let _ = write!(
                s,
                "c3: wifi strongest: {} ch {} rssi {}",
                ap.ssid.as_str(),
                ap.channel,
                ap.signal_strength
            );
            shared.host.notify_all(s.as_str()).await;
            station_config(ap.ssid, Some(ap.bssid))
        }
        None => station_config(default_ssid(), None),
    };
    let _ = controller.set_config(&config);
}

fn default_ssid() -> Ssid {
    secrets::WIFI_SSID.try_into().expect("WIFI_SSID too long")
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}

/// Two of these listen on [TCP_PORT], so there is always a socket ready for a new client. A
/// new client takes over from the current one (whose task then closes its connection): a
/// client that vanished without closing does not lock the next one out.
#[embassy_executor::task(pool_size = 2)]
async fn tcp_server(stack: Stack<'static>, shared: &'static Shared) {
    let mut rx_buf = [0u8; 8192];
    let mut tx_buf = [0u8; 4096];
    let mut out = [0u8; 1024];
    let mut client_changed = CLIENT.receiver().expect("CLIENT receivers");

    loop {
        if !stack.is_config_up() {
            stack.wait_config_up().await;
            if let Some(cfg) = stack.config_v4() {
                // Both tasks get here: the first one reports. (No await in between, and the C3
                // has no atomic swap: load + store is enough between tasks.)
                let ip = cfg.address.address().to_bits();
                if IPV4.load(Ordering::Relaxed) != ip {
                    IPV4.store(ip, Ordering::Relaxed);
                    let mut s = StrBuf::<96>::new();
                    let _ = write!(s, "c3: wifi up, ");
                    describe(&mut s);
                    shared.host.notify_all(s.as_str()).await;
                    let mut s = StrBuf::<64>::new();
                    let _ = write!(s, "wifi up\n{}\n:{TCP_PORT}", Ipv4Addr::from_bits(ip));
                    crate::display::status(s.as_str());
                }
            }
        }

        let mut socket = TcpSocket::new(stack, &mut rx_buf, &mut tx_buf);
        // Detects a client that vanished (WiFi off, sleep) while the C3 is only sending ticks.
        socket.set_timeout(Some(Duration::from_secs(20)));
        socket.set_keep_alive(Some(Duration::from_secs(5)));
        // Replies are small and the host waits for each one (OTA is stop-and-wait).
        socket.set_nagle_enabled(false);
        if socket.accept(TCP_PORT).await.is_err() {
            continue;
        }
        let me = NEXT_CLIENT.load(Ordering::Relaxed);
        NEXT_CLIENT.store(me + 1, Ordering::Relaxed);
        CLIENT.sender().send(me);
        let _ = client_changed.changed().await; // our own update
        TCP_OUT.open();
        {
            let mut s = StrBuf::<96>::new();
            match socket.remote_endpoint() {
                Some(ep) => {
                    let _ = write!(s, "c3: tcp client {ep}");
                }
                None => {
                    let _ = write!(s, "c3: tcp client");
                }
            }
            shared.host.notify_all(s.as_str()).await;
        }

        let (reader, mut writer) = socket.split();
        let pump = async {
            loop {
                let n = TCP_OUT.pipe.read(&mut out).await;
                if writer.write_all(&out[..n]).await.is_err() {
                    break;
                }
                // Push the frame out now: an OTA round trip waits for it.
                if writer.flush().await.is_err() {
                    break;
                }
            }
        };
        let taken_over = async {
            while client_changed.changed().await == me {}
        };
        let _ = select3(crate::host_loop(Link::Tcp, reader, shared), pump, taken_over).await;

        // The outbox belongs to the newest client: leave it alone if that is not us.
        if CLIENT.try_get() == Some(me) {
            TCP_OUT.close();
            shared.host.notify_all("c3: tcp client gone").await;
        } else {
            shared.host.notify_all("c3: tcp client replaced by a new one").await;
        }
        socket.abort();
        let _ = with_timeout(Duration::from_millis(500), socket.flush()).await;
    }
}

/// Id of the newest TCP client (see [tcp_server]).
static CLIENT: Watch<CriticalSectionRawMutex, u32, 2> = Watch::new();
static NEXT_CLIENT: AtomicU32 = AtomicU32::new(1);
