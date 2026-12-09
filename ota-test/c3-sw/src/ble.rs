//! BLE peripheral with the Nordic UART Service (NUS), serving one client like the USB serial:
//! the client writes the byte stream of COBS frames to RX, and gets the C3's frames as
//! notifications on TX, split at the ATT MTU. Frames are not aligned to BLE packets (a frame
//! can span several, a packet can hold several): the 0x00 delimiters do the framing, as on
//! the serial line and on TCP, so all three links share one host-side decoder.
//!
//! Security: both characteristics (and TX's subscription) need an authenticated link, so a
//! client must pair first, with pass key entry: the C3 "displays" `secrets::BLE_PIN` (fixed
//! pass key, from the trouble-host patch) and the user types it on the phone. LE Secure
//! Connections only. The C3 keeps no bonds (it has no storage for them yet), so the phone
//! pairs again on every connection, and must not keep a bond either.

use core::fmt::Write as _;

use bt_hci::controller::ExternalController;
use embassy_futures::{
    join::join3,
    select::{select, Either},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex as Cs, pipe::Pipe};
use esp_radio::ble::controller::BleConnector;
use fw_ota::StrBuf;
use trouble_host::prelude::*;

use crate::{
    links::{Link, BLE_OUT},
    secrets, Shared,
};

/// Advertised name.
const NAME: &str = "ota-c3";
/// Longest notification: ATT MTU 247 (the default packet pool) minus the 3-byte header.
const MAX_CHUNK: usize = 244;

/// The NUS service UUID, little-endian (advertising data byte order).
const NUS_UUID_LE: [u8; 16] = 0x6e400001_b5a3_f393_e0a9_e50e24dcca9e_u128.to_le_bytes();

/// Bytes the client wrote to RX, read by [crate::host_loop].
static BLE_IN: Pipe<Cs, 2048> = Pipe::new();

#[gatt_server]
struct Server {
    nus: Nus,
}

#[gatt_service(uuid = "6e400001-b5a3-f393-e0a9-e50e24dcca9e")]
struct Nus {
    /// Client -> C3.
    #[characteristic(uuid = "6e400002-b5a3-f393-e0a9-e50e24dcca9e", write, write_without_response, permissions(authenticated))]
    rx: heapless::Vec<u8, MAX_CHUNK>,
    /// C3 -> client.
    #[characteristic(uuid = "6e400003-b5a3-f393-e0a9-e50e24dcca9e", notify, permissions(authenticated))]
    tx: heapless::Vec<u8, MAX_CHUNK>,
}

type Controller = ExternalController<BleConnector<'static>, 20>;

/// The BLE host, advertising and connections. Never returns.
#[embassy_executor::task]
pub async fn ble_task(connector: BleConnector<'static>, shared: &'static Shared) {
    trouble_host::set_fixed_pass_key(Some(secrets::BLE_PIN));
    let controller: Controller = ExternalController::new(connector);
    let mut resources: HostResources<Controller, DefaultPacketPool, 1, 2> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_io_capabilities(IoCapabilities::DisplayOnly)
        .build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();
    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: NAME,
        appearance: &appearance::UNKNOWN,
    }))
    .expect("GATT server");

    let _ = join3(
        async {
            loop {
                if let Err(e) = runner.run().await {
                    let mut s = StrBuf::<96>::new();
                    let _ = write!(s, "c3: ble host error {e:?}");
                    shared.host.notify_all(s.as_str()).await;
                }
            }
        },
        // Requests from the client, for as long as the firmware runs (BLE_IN never ends).
        async {
            loop {
                crate::host_loop(Link::Ble, &BLE_IN, shared).await;
            }
        },
        async {
            loop {
                if let Err(e) = serve(&stack, &mut peripheral, &server, shared).await {
                    let mut s = StrBuf::<96>::new();
                    let _ = write!(s, "c3: ble error {e:?}");
                    shared.host.notify_all(s.as_str()).await;
                }
            }
        },
    )
    .await;
}

/// Advertises, then serves one connection until it closes.
async fn serve(
    stack: &Stack<'_, Controller, DefaultPacketPool>,
    peripheral: &mut Peripheral<'_, Controller, DefaultPacketPool>,
    server: &Server<'_>,
    shared: &'static Shared,
) -> Result<(), BleHostError<<Controller as embedded_io::ErrorType>::Error>> {
    let mut adv_data = [0; 31];
    let adv_len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteServiceUuids128(&[NUS_UUID_LE]),
        ],
        &mut adv_data[..],
    )?;
    let mut scan_data = [0; 31];
    let scan_len = AdStructure::encode_slice(
        &[AdStructure::CompleteLocalName(NAME.as_bytes())],
        &mut scan_data[..],
    )?;
    let advertiser = peripheral
        .advertise(
            // Slower than the default 160 ms: advertising takes radio time from WiFi.
            &AdvertisementParameters {
                interval_min: embassy_time::Duration::from_millis(500),
                interval_max: embassy_time::Duration::from_millis(600),
                ..Default::default()
            },
            Advertisement::ConnectableScannableUndirected {
                adv_data: &adv_data[..adv_len],
                scan_data: &scan_data[..scan_len],
            },
        )
        .await?;
    let conn = advertiser.accept().await?.with_attribute_server(server)?;
    {
        let mut s = StrBuf::<96>::new();
        let _ = write!(s, "c3: ble client {}", conn.raw().peer_address());
        shared.host.notify_all(s.as_str()).await;
    }
    BLE_IN.clear();
    BLE_OUT.open();
    // Ask for pairing right away (the phone would also start it at the first refused access).
    let _ = conn.raw().request_security();

    let events = async {
        loop {
            match conn.next().await {
                GattConnectionEvent::Disconnected { .. } => break,
                GattConnectionEvent::Gatt { event } => {
                    if let GattEvent::Write(w) = &event {
                        if w.handle() == server.nus.rx.handle {
                            w.with_data(|_offset, data| {
                                // Never blocks: a client that outruns the host loop loses data
                                // (the frame decoder then drops the broken frame).
                                let _ = BLE_IN.try_write(data);
                            });
                        }
                    }
                    // Also applies the permission checks of the attribute table.
                    if let Ok(reply) = event.accept() {
                        reply.send().await;
                    }
                }
                GattConnectionEvent::RequestConnectionParams(req) => {
                    let _ = req.accept(None, stack).await;
                }
                GattConnectionEvent::PassKeyDisplay(_) => {
                    shared.host.notify_all("c3: ble pairing, enter the pin on the client").await;
                }
                GattConnectionEvent::PairingComplete { security_level, .. } => {
                    let mut s = StrBuf::<96>::new();
                    let _ = write!(s, "c3: ble paired ({security_level:?})");
                    shared.host.notify_all(s.as_str()).await;
                }
                GattConnectionEvent::PairingFailed(e) => {
                    let mut s = StrBuf::<96>::new();
                    let _ = write!(s, "c3: ble pairing failed: {e:?}");
                    shared.host.notify_all(s.as_str()).await;
                }
                _ => {}
            }
        }
    };
    let pump = async {
        let mut chunk = [0u8; MAX_CHUNK];
        loop {
            let max = (conn.raw().att_mtu() as usize).saturating_sub(3).clamp(20, MAX_CHUNK);
            let n = BLE_OUT.pipe.read(&mut chunk[..max]).await;
            if server.nus.tx.notify_raw(&conn, &chunk[..n], false).await.is_err() {
                break;
            }
        }
    };
    if let Either::Second(()) = select(events, pump).await {
        // A failed notification: the link is gone or broken.
        let _ = conn.raw().disconnect();
    }
    BLE_OUT.close();
    shared.host.notify_all("c3: ble client gone").await;
    Ok(())
}
