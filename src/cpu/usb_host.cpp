// Host mode of the BF52x USB controller (MUSB core): the OP-1 as the A-device,
// a device behind an OTG adapter (usb_host_device.h). Enough for a PIO host
// driver: session, connect / disconnect, bus reset, control transfers on EP0
// and bulk / interrupt IN and OUT on the other endpoints. Not modelled: DMA,
// speed negotiation (the device is full speed), data toggles, NAK limits,
// babble, suspend, SRP, the VBUS control interrupts (USB_OTG_VBUS_IRQ).
// VBUS comes from the power IC's 5 V out (SetVbusSource): with it off a session
// reads the ID pin only (A plug 0x01, B plug 0x81), with it on the VBUS bits
// read valid (0x18) and an A-device session is in host mode; the 5 V going off
// under host mode raises VBUSERROR (0x80) in INTRUSB.
//
// Bits (Linux drivers/usb/musb/musb_regs.h; the BF52x register names in
// tools/re/data/bf52x_mmr.json):
//   USB_OTG_DEV_CTL (+0x100): SESSION 0x01, HOST_MODE 0x04, VBUS 0x18, FSDEV 0x40, B_DEVICE 0x80
//   INTRUSB: CONNECT 0x10, DISCONNECT 0x20
//   POWER: RESET 0x08
//   CSR0 (host): RXPKTRDY 0x01, TXPKTRDY 0x02, RXSTALL 0x04, SETUPPKT 0x08, ERROR 0x10, REQPKT 0x20,
//                STATUSPKT 0x40, NAKTIMEOUT 0x80, FLUSHFIFO 0x100; RXPKTRDY / RXSTALL / ERROR / NAKTIMEOUT
//                are cleared by writing 0
//   RXCSR (host): RXPKTRDY 0x01, FIFOFULL 0x02, ERROR 0x04, NAKTIMEOUT 0x08, FLUSHFIFO 0x10, REQPKT 0x20,
//                 RXSTALL 0x40
//   TXCSR (host): TXPKTRDY 0x01, ERROR 0x04, FLUSHFIFO 0x08, RXSTALL 0x20
//   TXTYPE / RXTYPE: target endpoint bits 0..3, protocol bits 4..5
// The BF52x core is not multipoint: the target address is USB_FADDR.
//
// Device mode is untouched: without a downstream device (OP1EMU_USBHOST_MIDI
// unset) HostRead / HostWrite return false at once and DEV_CTL reads 0 as before.

#include "usb.h"
#include "usb_host_device.h"
#include "utils/log.h"

#include <algorithm>
#include <cstring>

namespace {
constexpr u32 kFaddr = 0x00, kPower = 0x04, kIntrUsb = 0x18, kDevCtl = 0x100;
constexpr u16 kCsr0RxPktRdy = 0x01, kCsr0TxPktRdy = 0x02, kCsr0RxStall = 0x04, kCsr0SetupPkt = 0x08,
              kCsr0Error = 0x10, kCsr0ReqPkt = 0x20, kCsr0StatusPkt = 0x40, kCsr0NakTimeout = 0x80,
              kCsr0Flush = 0x100;
constexpr u16 kRxPktRdy = 0x01, kRxFifoFull = 0x02, kRxError = 0x04, kRxNakTimeout = 0x08, kRxFlush = 0x10,
              kRxReqPkt = 0x20, kRxStall = 0x40;
constexpr u16 kTxPktRdy = 0x01, kTxError = 0x04, kTxFlush = 0x08, kTxRxStall = 0x20;
constexpr std::size_t kEp0Max = 64;
}  // namespace

USB::~USB() = default;

void USB::SetDownstream(std::unique_ptr<UsbDownstreamDevice> device) { downstream_ = std::move(device); }

bool USB::HostActive() const { return downstream_ && session_ && Boost() && downstream_->AdapterIn(NowNs()); }

u32 USB::HostOffset(u32 offset) const {
    if (offset >= 0x40 && offset < 0x70) return 0x200 + index * 0x40 + (offset - 0x40);
    return offset;
}

bool USB::HostRead(u32 offset, u32* value) {
    if (!downstream_) return false;
    if (offset == kDevCtl) {
        const uint64_t now = NowNs();
        const bool adapter = downstream_->AdapterIn(now);
        const u32 vb = Boost() ? 0x18 : 0;
        u32 v = 0;
        if (!session_) v = (adapter ? 0x00 : 0x80) | vb;
        else if (!adapter) v = 0x81 | vb;                     // B-device: no host mode
        else if (!vb) v = 0x01;                               // A-device, no 5 V yet: the ID pin only
        else v = 0x01 | 0x04 | 0x18 | (downstream_->Attached(now) ? 0x40 : 0);
        *value = v;
        return true;
    }
    if (offset == kIntrUsb) {
        *value = RegisterDevice::Read32(offset) | hostIntrUsb_;
        return true;
    }
    if (!HostActive()) return false;
    if (offset == kPower) {
        *value = RegisterDevice::Read32(offset) | (resetting_ ? 0x08 : 0);
        return true;
    }
    const u32 o = HostOffset(offset);
    if (o < 0x200 || o >= 0x200 + USB_NUM_ENDPOINTS * 0x40) return false;
    const int ep = (o - 0x200) / 0x40;
    const u32 reg = (o - 0x200) % 0x40;
    auto& e = endpoints[ep];
    if (ep == 0 && reg == 0x04) {
        *value = hostCsr0_ | (e.dataPacketReceived ? kCsr0RxPktRdy : 0) | (e.dataPacketInFIFO ? kCsr0TxPktRdy : 0);
        return true;
    }
    if (ep != 0 && reg == 0x0C) {
        *value = hostRxCsr_[ep] | (e.dataPacketReceived ? kRxPktRdy : 0) | (hostRxReq_[ep] ? kRxReqPkt : 0) |
                 (e.rxFifo.size() >= e.rxMaxPacketSize && e.rxMaxPacketSize ? kRxFifoFull : 0);
        return true;
    }
    if (ep != 0 && reg == 0x04) {
        *value = (e.dataPacketInFIFO ? kTxPktRdy : 0) | (e.txFifo.empty() ? 0 : 0x02);
        return true;
    }
    if (reg == 0x10) {                                         // RXCOUNT (COUNT0)
        *value = u32(e.rxFifo.size());
        return true;
    }
    return false;
}

bool USB::HostWrite(u32 offset, u32 value) {
    if (!downstream_) return false;
    if (offset == kDevCtl) {
        const bool was = HostActive();
        session_ = value & 0x01;
        if (was && !HostActive()) {
            downstream_->Reset();
            if (devConnected_) {
                devConnected_ = false;
                hostIntrUsb_ |= 0x20;
            }
        }
        return true;
    }
    if (offset == kIntrUsb) {
        hostIntrUsb_ &= ~u8(value);
        return false;                                          // the device-mode bits too
    }
    if (!HostActive()) return false;
    if (offset == kPower) {
        const bool reset = value & 0x08;
        if (resetting_ && !reset) {
            downstream_->Reset();
            hostPendingAddr_ = -1;
        }
        resetting_ = reset;
        return false;
    }
    const u32 o = HostOffset(offset);
    if (o < 0x200 || o >= 0x200 + USB_NUM_ENDPOINTS * 0x40) return false;
    const int ep = (o - 0x200) / 0x40;
    const u32 reg = (o - 0x200) % 0x40;
    auto& e = endpoints[ep];
    if (ep == 0 && reg == 0x04) {
        HostControl(value);
        return true;
    }
    if (ep != 0 && reg == 0x0C) {                              // RXCSR
        hostRxCsr_[ep] &= u16(value) | ~(kRxError | kRxNakTimeout | kRxStall);
        if (!(value & kRxPktRdy) || (value & kRxFlush)) {
            e.rxFifo = {};
            e.dataPacketReceived = false;
        }
        if (value & kRxReqPkt) hostRxReq_[ep] = true;
        return true;
    }
    if (ep != 0 && reg == 0x04) {                              // TXCSR
        if (value & kTxFlush) e.txFifo = {};
        if (value & kTxPktRdy) {
            std::vector<uint8_t> data;
            while (!e.txFifo.empty()) { data.push_back(e.txFifo.front()); e.txFifo.pop(); }
            if (funcAddr != downstream_->Address() || !downstream_->Out(hostTxTarget_[ep], data.data(), data.size(), NowNs()))
                (void)kTxError;                                // no NAK limit modelled: dropped, as acknowledged
            epTxInterrupts |= u8(1 << ep);
        }
        (void)kTxRxStall;
        return true;
    }
    if (reg == 0x14) hostTxTarget_[ep] = value & 0x0F;         // TXTYPE: the device-mode field keeps the rest
    if (reg == 0x1C) hostRxTarget_[ep] = value & 0x0F;         // RXTYPE
    if (o != offset) {                                         // an indexed alias: the endpoint's own register
        RegisterDevice::Write32(o, value);
        return true;
    }
    return false;
}

void USB::HostControl(u32 v) {
    auto& e = endpoints[0];
    if (v & kCsr0Flush) {
        e.txFifo = {};
        e.rxFifo = {};
        e.dataPacketReceived = false;
    }
    hostCsr0_ &= u16(v) | ~(kCsr0RxStall | kCsr0Error | kCsr0NakTimeout);
    if (!(v & kCsr0RxPktRdy)) {
        e.rxFifo = {};
        e.dataPacketReceived = false;
    }
    auto take = [&]() {
        std::vector<uint8_t> d;
        while (!e.txFifo.empty()) { d.push_back(e.txFifo.front()); e.txFifo.pop(); }
        return d;
    };
    const bool addrOk = funcAddr == downstream_->Address() && devConnected_;
    bool done = true;
    if ((v & (kCsr0SetupPkt | kCsr0TxPktRdy)) == (kCsr0SetupPkt | kCsr0TxPktRdy)) {
        const auto d = take();
        hostCtrlOut_.clear();
        hostCtrlIn_.clear();
        hostCtrlInPos_ = 0;
        hostCtrlOk_ = false;
        if (d.size() != 8 || !addrOk) {
            hostCsr0_ |= kCsr0Error;
        } else {
            std::memcpy(&hostSetup_, d.data(), 8);
            if ((hostSetup_.bmRequestType & 0x80) || hostSetup_.wLength == 0) {
                hostCtrlOk_ = downstream_->Control(hostSetup_, hostCtrlOut_, hostCtrlIn_);
                if (!hostCtrlOk_) hostCsr0_ |= kCsr0RxStall;
                else if (hostSetup_.bRequest == 0x05 && hostSetup_.bmRequestType == 0) hostPendingAddr_ = hostSetup_.wValue & 0x7F;
            }
        }
    } else if ((v & (kCsr0StatusPkt | kCsr0TxPktRdy)) == kCsr0TxPktRdy) {          // OUT data stage
        const auto d = take();
        if (!addrOk) hostCsr0_ |= kCsr0Error;
        else {
            hostCtrlOut_.insert(hostCtrlOut_.end(), d.begin(), d.end());
            if (hostCtrlOut_.size() >= hostSetup_.wLength || d.size() < kEp0Max) {
                hostCtrlOk_ = downstream_->Control(hostSetup_, hostCtrlOut_, hostCtrlIn_);
                if (!hostCtrlOk_) hostCsr0_ |= kCsr0RxStall;
            }
        }
    } else if ((v & (kCsr0StatusPkt | kCsr0ReqPkt)) == kCsr0ReqPkt) {              // IN data stage
        if (!addrOk) hostCsr0_ |= kCsr0Error;
        else if (!hostCtrlOk_) hostCsr0_ |= kCsr0RxStall;
        else {
            const std::size_t n = std::min(kEp0Max, hostCtrlIn_.size() - hostCtrlInPos_);
            writeHostToDeviceFIFO(0, hostCtrlIn_.data() + hostCtrlInPos_, n);
            hostCtrlInPos_ += n;
            e.dataPacketReceived = true;
        }
    } else if ((v & (kCsr0StatusPkt | kCsr0ReqPkt)) == (kCsr0StatusPkt | kCsr0ReqPkt)) {  // IN status (zero length)
        if (!addrOk) hostCsr0_ |= kCsr0Error;
        else {
            e.dataPacketReceived = true;
            if (hostPendingAddr_ >= 0) downstream_->SetAddress(u8(hostPendingAddr_));
            hostPendingAddr_ = -1;
        }
    } else if ((v & (kCsr0StatusPkt | kCsr0TxPktRdy)) == (kCsr0StatusPkt | kCsr0TxPktRdy)) {  // OUT status
        take();
        if (!addrOk) hostCsr0_ |= kCsr0Error;
    } else {
        done = false;                                          // a clear or a flush: no transaction
    }
    if (done) epTxInterrupts |= 1;
}

bool USB::HostService() {
    const uint64_t now = NowNs();
    const bool host = HostActive();
    if (powered_ && session_ && !Boost()) hostIntrUsb_ |= 0x80;   // VBUSERROR: the 5 V went under host mode
    powered_ = host;
    const bool attached = host && downstream_->Attached(now);
    if (attached && !devConnected_) {
        devConnected_ = true;
        hostIntrUsb_ |= 0x10;
        downstream_->Reset();
    } else if (!attached && devConnected_) {
        devConnected_ = false;
        hostIntrUsb_ |= 0x20;
    }
    if (!host) return false;
    for (int ep = 1; ep < USB_NUM_ENDPOINTS; ep++) {
        auto& e = endpoints[ep];
        if (!hostRxReq_[ep] || e.dataPacketReceived || !devConnected_) continue;
        if (funcAddr != downstream_->Address()) {
            hostRxCsr_[ep] |= kRxError;
            hostRxReq_[ep] = false;
            epRxInterrupts |= u8(1 << ep);
            continue;
        }
        std::vector<uint8_t> data;
        const std::size_t maxp = e.rxMaxPacketSize ? e.rxMaxPacketSize : 64;
        if (!downstream_->In(hostRxTarget_[ep], maxp, now, data)) continue;  // NAK: retried, no NAK limit
        writeHostToDeviceFIFO(ep, data.data(), data.size());
        e.dataPacketReceived = true;
        hostRxReq_[ep] = false;
        epRxInterrupts |= u8(1 << ep);
    }
    return true;
}
