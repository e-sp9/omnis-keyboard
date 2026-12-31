//! The Bluetooth controller of the left hand as RMK sees it. `Tunnel` answers
//! what is for Studio on the way, and both sides share the room for packets
//! that the controller has. Besides, the keyboard goes on advertising while it
//! is connected, for Web Bluetooth finds a keyboard by that alone. Nobody can
//! connect to it by then.
use crate::studio::{self, Link, Message, Way};
use bt_hci::{
    ControllerToHostPacket, PacketKind, WriteHci,
    cmd::{
        Cmd, Error, SyncCmd, controller_baseband::*, info::*, le::*, link_control::*, status::*,
    },
    controller::{Controller, ControllerCmdAsync, ControllerCmdSync},
    data::{AclPacket, IsoPacket, SyncPacket},
    param::{AddrKind, AdvChannelMap, AdvFilterPolicy, AdvKind, BdAddr, ConnHandle},
};
use core::{
    cell::{Cell, RefCell},
    future::pending,
};
use embassy_futures::select::{Either3, select3};
use embassy_time::{Duration, Instant, Timer};
use embedded_io::ErrorType;
use omnis_core::{
    bonds::Mark,
    gatt::{Change, Heard, PACKET, Tunnel, scan_response},
};

/// What the controller can do besides the commands of HCI.
pub trait Raw: ErrorType {
    /// The next packet for the host. Nothing is lost if this is dropped.
    async fn get(&self, buffer: &mut [u8]) -> Result<PacketKind, Self::Error>;
    fn put(&self, packet: &[u8]) -> Result<(), Self::Error>;
    /// Whether to listen at every interval of this link. Else only at every
    /// few, as RMK has agreed with the host.
    async fn attend(&self, link: ConnHandle, on: bool);
}
/// The largest packet of the controller.
pub const BUFFER: usize = 259;
/// Packets under way that RMK may have. The controller has room for this many
/// more than those of `gatt`.
pub const RMKS: u8 = 3;
/// How long to listen closely after a question. Studio has the next one at
/// once while it reads or writes settings.
const ATTEND: Duration = Duration::from_secs(3);

#[derive(Clone, Copy, PartialEq, Eq)]
enum Advertising {
    Off,
    Rmk,
    Beacon,
}
pub struct Radio<C> {
    inner: C,
    tunnel: RefCell<Tunnel>,
    advertising: Cell<Advertising>,
    /// As RMK has it when it looks for a host.
    address: Cell<AddrKind>,
    data: Cell<(u8, [u8; 31])>,
    /// The link to the host, and until when to listen closely to it.
    link: Cell<Option<ConnHandle>>,
    attend: Cell<Option<Instant>>,
    /// The pairing whose key RMK has given for it.
    mark: Cell<Option<Mark>>,
}
impl<C> Radio<C>
where
    C: Raw
        + ControllerCmdSync<LeSetAdvParams>
        + ControllerCmdSync<LeSetAdvData>
        + ControllerCmdSync<LeSetScanResponseData>
        + ControllerCmdSync<LeSetAdvEnable>,
{
    pub fn new(inner: C) -> Self {
        Self {
            inner,
            tunnel: Default::default(),
            advertising: Cell::new(Advertising::Off),
            address: Cell::new(AddrKind::RANDOM),
            data: Default::default(),
            link: Cell::new(None),
            attend: Cell::new(None),
            mark: Cell::new(None),
        }
    }
    /// Send what may go out by now.
    fn flush(&self) {
        let mut tunnel = self.tunnel.borrow_mut();
        // What is pressed, only to a Studio that still watches.
        tunnel.hush(!studio::watched());
        while let Some(packet) = tunnel.due() {
            // Only a link that has just ended does not take it. Then nobody
            // has got the answer, and what it was for is not done.
            if self.inner.put(packet.bytes()).is_ok()
                && let Some(order) = packet.order
            {
                studio::answered(order)
            }
        }
    }
    /// Look after advertising and listening. The time to do so again, if no
    /// packet comes before.
    async fn upkeep(&self) -> Option<Instant> {
        let end = studio::near().filter(|_| self.tunnel.borrow().encrypted());
        match self.advertising.get() {
            Advertising::Off if end.is_some() => {
                self.advertising.set(Advertising::Beacon);
                self.beacon().await
            }
            Advertising::Beacon if end.is_none() => self.silence().await,
            _ => (),
        }
        if self.attend.get().is_some_and(|t| t <= Instant::now()) {
            self.attend.set(None);
            if let Some(link) = self.link.get() {
                self.inner.attend(link, false).await
            }
        }
        let end = end.filter(|_| self.advertising.get() == Advertising::Beacon);
        [end, self.attend.get()].into_iter().flatten().min()
    }
    /// If the controller refuses a part of it, Studio is not found. That is
    /// no reason to end the connection.
    async fn beacon(&self) {
        let interval = bt_hci::param::Duration::from_millis(1_000);
        let _ = self
            .inner
            .exec(&LeSetAdvParams::new(
                interval,
                interval,
                AdvKind::AdvScanInd,
                self.address.get(),
                AddrKind::PUBLIC,
                BdAddr::default(),
                AdvChannelMap::ALL,
                AdvFilterPolicy::default(),
            ))
            .await;
        let (len, mut data) = self.data.get();
        // The same without the flag that it is looking for a host.
        if let [2, 1, flags, ..] = &mut data {
            *flags &= !3
        }
        let _ = self.inner.exec(&LeSetAdvData::new(len, data)).await;
        self.respond().await;
        let _ = self.inner.exec(&LeSetAdvEnable::new(true)).await;
    }
    /// The answer to a computer that scans.
    async fn respond(&self) {
        let service = scan_response();
        let mut data = [0; 31];
        data[..service.len()].copy_from_slice(&service);
        let response = LeSetScanResponseData::new(service.len() as u8, data);
        let _ = self.inner.exec(&response).await;
    }
    async fn silence(&self) {
        self.advertising.set(Advertising::Off);
        let _ = self.inner.exec(&LeSetAdvEnable::new(false)).await;
    }
    /// There is no link to a host, or a new one. Nothing of the old one is
    /// left.
    fn over(&self) {
        studio::gone(Link::Air);
        self.link.set(None);
        self.attend.set(None);
        self.mark.set(None)
    }
    /// Look at a packet for RMK. False: it is not for RMK.
    async fn see(&self, kind: PacketKind, packet: &mut [u8]) -> bool {
        match kind {
            PacketKind::Event => {
                let change = self.tunnel.borrow_mut().event(packet);
                match change {
                    Some(Change::Linked) => {
                        self.over();
                        self.advertising.set(Advertising::Off);
                        let link = u16::from_le_bytes([packet[4], packet[5]]);
                        self.link.set(Some(ConnHandle::new(link)))
                    }
                    Some(Change::Gone) => {
                        self.over();
                        // Before RMK knows, for it will advertise next.
                        if self.advertising.get() == Advertising::Beacon {
                            self.silence().await
                        }
                    }
                    Some(Change::Encrypted) => {
                        if let Some(mark) = self.mark.get() {
                            let wanted = studio::encrypted(mark);
                            self.tunnel.borrow_mut().restore(wanted)
                        }
                    }
                    None => (),
                }
                true
            }
            PacketKind::AclData => {
                let (taken, heard) = self.tunnel.borrow_mut().hear(packet);
                match heard {
                    Some(Heard::Question(port, report)) => {
                        studio::try_ask(Way::Air(port), report);
                        let before = self.attend.replace(Some(Instant::now() + ATTEND));
                        if let Some(link) = self.link.get()
                            && before.is_none()
                        {
                            self.inner.attend(link, true).await
                        }
                    }
                    Some(Heard::Wanted(ports)) => studio::subscribed(ports),
                    None => (),
                }
                !taken
            }
            _ => true,
        }
    }
}

impl<C: ErrorType> ErrorType for Radio<C> {
    type Error = C::Error;
}
impl<C> Controller for Radio<C>
where
    C: Controller
        + Raw
        + ControllerCmdSync<LeSetAdvParams>
        + ControllerCmdSync<LeSetAdvData>
        + ControllerCmdSync<LeSetScanResponseData>
        + ControllerCmdSync<LeSetAdvEnable>,
{
    type Buffer<'a> = [u8; BUFFER];
    fn alloc_buf(&self) -> Result<Self::Buffer<'_>, Self::Error> {
        Ok([0; BUFFER])
    }
    async fn write_acl_data(&self, packet: &AclPacket<'_>) -> Result<(), Self::Error> {
        let mut bytes = [0; PACKET];
        if packet.write_hci(&mut bytes[..]).is_err() {
            // Longer than the controller has said it may be.
            return self.inner.write_acl_data(packet).await;
        }
        self.tunnel.borrow_mut().pass(&mut bytes);
        self.inner.put(&bytes)?;
        self.flush();
        Ok(())
    }
    async fn write_sync_data(&self, packet: &SyncPacket<'_>) -> Result<(), Self::Error> {
        self.inner.write_sync_data(packet).await
    }
    async fn write_iso_data(&self, packet: &IsoPacket<'_>) -> Result<(), Self::Error> {
        self.inner.write_iso_data(packet).await
    }
    async fn read<'a>(
        &self,
        buffer: &'a mut Self::Buffer<'_>,
    ) -> Result<ControllerToHostPacket<'a>, Self::Error> {
        let kind = loop {
            self.flush();
            let next = self.upkeep().await;
            let later = async {
                match next {
                    Some(time) => Timer::at(time).await,
                    None => pending().await,
                }
            };
            let answers = studio::for_air(|port, message| {
                let mut tunnel = self.tunnel.borrow_mut();
                match message {
                    Message::Answer(report, order) => tunnel.reply(port, report, order),
                    Message::News(Some(report)) => tunnel.tell(port, report),
                    Message::News(None) => tunnel.hush(port.bit()),
                }
            });
            if let Either3::First(kind) = select3(self.inner.get(buffer), answers, later).await {
                let kind = kind?;
                if self.see(kind, buffer).await
                    && ControllerToHostPacket::from_hci_bytes_with_kind(kind, buffer).is_ok()
                {
                    break kind;
                }
            }
        };
        Ok(
            ControllerToHostPacket::from_hci_bytes_with_kind(kind, buffer)
                .unwrap()
                .0,
        )
    }
}

macro_rules! pass {
    ($how:ident: $($command:ident $(<$life:lifetime>)?),* $(,)?) => {$(
        impl<$($life,)? C> $how<$command $(<$life>)?> for Radio<C>
        where
            Self: Controller<Error = C::Error>,
            C: $how<$command $(<$life>)?>,
        {
            pass!($how $command $(<$life>)?);
        }
    )*};
    (ControllerCmdSync $command:ty) => {
        async fn exec(
            &self,
            command: &$command,
        ) -> Result<<$command as SyncCmd>::Return, Error<Self::Error>> {
            self.inner.exec(command).await
        }
    };
    (ControllerCmdAsync $command:ty) => {
        async fn exec(&self, command: &$command) -> Result<(), Error<Self::Error>> {
            self.inner.exec(command).await
        }
    };
}
pass!(ControllerCmdSync:
    SetEventMask, SetEventMaskPage2, HostBufferSize, SetControllerToHostFlowControl,
    HostNumberOfCompletedPackets<'a>, Disconnect, ReadBdAddr, ReadRssi,
    LeSetEventMask, LeSetRandomAddr, LeReadLocalSupportedFeatures, LeRand,
    LeSetScanParams, LeSetScanEnable, LeSetExtScanEnable, LeSetExtAdvEnable<'a>,
    LeCreateConnCancel, LeReadFilterAcceptListSize, LeClearFilterAcceptList,
    LeAddDeviceToFilterAcceptList, LeAddDeviceToResolvingList,
    LeRemoveDeviceFromResolvingList, LeClearResolvingList, LeSetAddrResolutionEnable,
    LeSetResolvablePrivateAddrTimeout, LeSetPrivacyMode, LeSetScanResponseData,
);
pass!(ControllerCmdAsync: LeConnUpdate, LeCreateConn, LeEnableEncryption, LeSetPhy);

/// The rest of what RMK orders goes through here on its way.
macro_rules! watch {
    ($($command:ty: |$radio:ident, $c:ident| $body:expr),* $(,)?) => {$(
        impl<C> ControllerCmdSync<$command> for Radio<C>
        where
            Self: Controller<Error = C::Error>,
            C: Raw
                + ControllerCmdSync<LeSetAdvParams>
                + ControllerCmdSync<LeSetAdvData>
                + ControllerCmdSync<LeSetScanResponseData>
                + ControllerCmdSync<LeSetAdvEnable>
                + ControllerCmdSync<$command>,
        {
            async fn exec(
                &self,
                $c: &$command,
            ) -> Result<<$command as SyncCmd>::Return, Error<Self::Error>> {
                let $radio = self;
                $body
            }
        }
    )*};
}
watch! {
    Reset: |radio, command| {
        radio.tunnel.take();
        radio.advertising.set(Advertising::Off);
        radio.over();
        radio.inner.exec(command).await
    },
    // Before the link is encrypted, with a new pairing and an old one alike.
    LeLongTermKeyRequestReply: |radio, command| {
        let params = command.params();
        if radio.link.get() == Some(params.handle) {
            radio.mark.set(Some(Mark::new(&params.long_term_key)))
        }
        radio.inner.exec(command).await
    },
    LeReadBufferSize: |radio, command| {
        let mut size = radio.inner.exec(command).await?;
        size.total_num_le_acl_data_packets = size.total_num_le_acl_data_packets.min(RMKS);
        Ok(size)
    },
    LeSetAdvParams: |radio, command| {
        if radio.advertising.get() == Advertising::Beacon {
            radio.silence().await
        }
        radio.advertising.set(Advertising::Rmk);
        radio.address.set(command.params().own_addr_kind);
        radio.inner.exec(command).await
    },
    LeSetAdvData: |radio, command| {
        let params = command.params();
        radio.data.set((params.data_len, params.data));
        radio.inner.exec(command).await
    },
    LeSetAdvEnable: |radio, command| {
        if *command.params() {
            radio.respond().await
        } else {
            // Also the end of a beacon, if this comes late. It is sent again
            // with the next packet.
            radio.advertising.set(Advertising::Off)
        }
        radio.inner.exec(command).await
    },
}
