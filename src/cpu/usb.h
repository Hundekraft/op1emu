#pragma once

#include <atomic>

#include "io.h"
#include <functional>
#include <deque>
#include <queue>
#include <mutex>
#include <vector>
#include <queue>
#include <memory>

class UsbDownstreamDevice;

struct __attribute__ ((__packed__)) USBSetupBytes {
    union {
        struct {
            union {
                struct {
                    u8 bmRequestType;
                    u8 bRequest;
                };
                u16 wRequestAndType;
            };
            u16 wValue;
            u16 wIndex;
            u16 wLength;
        };
        struct {
            u32 bytes0;
            u32 bytes1;
        };
    };
};

class USBDevice {
public:
    virtual ~USBDevice() {}

    using ReplyCallback = std::function<void(const u8*, std::size_t)>;
    using WriteDoneCallback = std::function<void()>;

    virtual void HandleSetupPacket(USBSetupBytes setup, const u8* data, std::size_t length, ReplyCallback callback) = 0;
    virtual void HandleDataWrite(int ep, int interval, const u8* data, std::size_t length, WriteDoneCallback callback) = 0;
    virtual void HandleDataRead(int ep, int interval, std::size_t limit, ReplyCallback callback) = 0;
    // The host went away: forget the data transfers it is still waiting for (not EP0's).
    virtual void CancelPending() {}
    // The firmware has enabled the controller and connected to the bus (SOFT_CONN).
    // A host cannot enumerate the device before that: nothing answers its requests.
    virtual bool IsConnected() const { return true; }
    // No control transfer is waiting on EP0 or under way. A setup sent before
    // the last one is answered queues behind it, and the answer goes to the
    // later one's callback.
    virtual bool ControlIdle() { return true; }
};


// Number of endpoints
#define USB_NUM_ENDPOINTS    8
#define USB_NUM_DMA_CHANNELS 8

// Endpoint state
struct USBEndpoint {
    u8 txType = 0;
    u8 txInterval = 0;
    u8 rxType = 0;
    u8 rxInterval = 0;

    std::queue<uint8_t> txFifo;
    std::queue<uint8_t> rxFifo;

    std::vector<uint8_t> txBuffer;
    std::size_t txLimit = 0;
    USBDevice::ReplyCallback txCallback = nullptr;
    std::deque<std::size_t> txShortEnds;   // txBuffer offsets just after each short packet (transfer ends)
    std::vector<uint8_t> rxBuffer;          // the host's OUT data not in the FIFO yet (ProcessTransfer() moves it)
    bool rxZeroLength = false;              // a zero-length OUT packet waits for ProcessTransfer()
    USBDevice::WriteDoneCallback rxCallback = nullptr;

    u16 txCount = 0;

    u16 txMaxPacketSize = 0;
    bool dataPacketReceived = false;
    bool dataPacketInFIFO = false;
    bool dataEnded = false;
    bool dmaMode1Enabled = false;
    bool dmaRequestEnabled = false;
    bool isocTransferEnabled = false;
    bool dataPacketInFIFOAutoSet = false;
    bool dataPacketReceivedAutoClear = false;
    u16 rxMaxPacketSize = 0;
};

// DMA Channel state
struct USBDMAChannel {
    u16 ctrl = 0;
    u32 addr = 0;
    u32 count = 0;
    bool enabled = false;
    bool txDirection = false; // true=TX, false=RX
    bool interruptEnabled = false;
    bool mode1 = false;
    u8 epnum = 0;
};

class USB: public RegisterDevice, public USBDevice {
public:
    USB(u32 baseAddr);
    ~USB() override;

    void BindInterrupt(int int0, int int1, int int2, int dmaint, InterruptHandler callback);

    void Read(u32 offset, void* buffer, u32 length) override;
    void Write(u32 offset, const void* buffer, u32 length) override;

    void HandleSetupPacket(USBSetupBytes setup, const u8* data, std::size_t length, ReplyCallback callback) override;
    void HandleDataWrite(int ep, int interval, const u8* data, std::size_t length, WriteDoneCallback callback) override;
    void HandleDataRead(int ep, int interval, std::size_t limit, ReplyCallback callback) override;
    void CancelPending() override;

    bool IsConnected() const override {
        return enabled.load(std::memory_order_relaxed) && connected.load(std::memory_order_relaxed);
    }
    bool ControlIdle() override;

    void ProcessWithInterrupt(int ivg) override;
    // ProcessWithInterrupt() has work: the USB is enabled (GLOBAL_ENA), and
    // the guest accessed it or the host sent a request since the last call.
    // Called on the thread that hands the USB a host request (the USB/IP
    // loop), after the request is visible to NeedsService().
    void SetHostRequestCallback(std::function<void()> callback) { onHostRequest_ = std::move(callback); }
    bool NeedsService() const {
        return enabled.load(std::memory_order_relaxed) && (touched_ || hostRequest_.load(std::memory_order_acquire));
    }
    // The host's half of that: a request came in from the USB/IP loop.
    bool HostRequestPending() const { return enabled.load(std::memory_order_relaxed) && hostRequest_.load(std::memory_order_acquire); }

    // Host mode (usb_host.cpp): a device behind an OTG adapter, and guest
    // time for its script. Without one the controller is device-only, as before.
    void SetDownstream(std::unique_ptr<UsbDownstreamDevice> device);
    void SetTimeSource(std::function<uint64_t()> nowNs) { nowNs_ = std::move(nowNs); }
    // The 5 V out (the power IC's OTG boost, power_ic.h): VBUS valid and host
    // mode need it. Unset: off.
    void SetVbusSource(std::function<bool()> on) { vbusOn_ = std::move(on); }
    // The guest started a session with the adapter in: the controller is the A-device (host).
    bool HostActive() const;

    u32 Read32(u32 offset) override {
        touched_ = true;
        return RegisterDevice::Read32(offset);
    }
    void Write32(u32 offset, u32 value) override {
        touched_ = true;
        RegisterDevice::Write32(offset, value);
    }

protected:
    void UpdateInterrupts();
    void ProcessTransfer();

    u16 ReadFifo(int ep);
    void WriteFifo(int ep, u16 value);

    std::size_t writeHostToDeviceFIFO(int ep, const u8* data, std::size_t length);
    std::size_t readDeviceToHostFIFO(int ep, u8* data, std::size_t length);

protected:
    // Host mode (usb_host.cpp). HostRead/HostWrite return false for a register they leave to device mode.
    bool HostRead(u32 offset, u32* value);
    bool HostWrite(u32 offset, u32 value);
    bool HostService();                    // ProcessTransfer(): true in host mode (the device path is skipped)
    void HostControl(u32 csr0);
    u32 HostOffset(u32 offset) const;      // the indexed 0x40..0x6F block -> the endpoint's own block
    uint64_t NowNs() const { return nowNs_ ? nowNs_() : 0; }

    std::unique_ptr<UsbDownstreamDevice> downstream_;
    std::function<uint64_t()> nowNs_;
    std::function<bool()> vbusOn_;
    bool Boost() const { return vbusOn_ && vbusOn_(); }
    bool powered_ = false;                 // host mode had the 5 V: losing it is a VBUS error
    bool session_ = false;                 // USB_OTG_DEV_CTL SESSION
    bool resetting_ = false;               // POWER RESET held
    bool devConnected_ = false;            // CONNECT raised, DISCONNECT not yet
    u8 hostIntrUsb_ = 0;                   // INTRUSB CONNECT (0x10) / DISCONNECT (0x20) / VBUSERROR (0x80), W1C
    u16 hostCsr0_ = 0;                     // host CSR0 status bits (RXSTALL, ERROR, NAKTIMEOUT)
    u16 hostRxCsr_[USB_NUM_ENDPOINTS] = {};    // host RXCSR status bits (RXSTALL, ERROR)
    bool hostRxReq_[USB_NUM_ENDPOINTS] = {};   // REQPKT: an IN token outstanding (retried until the device has data)
    u8 hostRxTarget_[USB_NUM_ENDPOINTS] = {};  // RXTYPE bits 0..3
    u8 hostTxTarget_[USB_NUM_ENDPOINTS] = {};  // TXTYPE bits 0..3
    USBSetupBytes hostSetup_ = {};
    std::vector<uint8_t> hostCtrlOut_, hostCtrlIn_;
    std::size_t hostCtrlInPos_ = 0;
    bool hostCtrlOk_ = false;
    int hostPendingAddr_ = -1;             // SET_ADDRESS, applied after its status stage

    // Since the last ProcessWithInterrupt(): a guest access, a host request.
    bool touched_ = true;
    std::atomic<bool> hostRequest_{false};
    std::function<void()> onHostRequest_;
    void HostRequested() {
        hostRequest_.store(true);
        if (onHostRequest_) onHostRequest_();
    }

    // Connection state. It and `enabled` are written by the guest on the CPU
    // thread and read by the USB/IP loop (IsConnected()).
    std::atomic<bool> connected{false};

    // Common registers
    u8 funcAddr = 0;
    bool highSpeedMode = false;
    bool highSpeedEnabled = true;
    bool isocUpdateEnabled = false;
    u8 epTxInterrupts = 0;
    u8 epTxIntsEnabled = 0xFF;
    u8 epRxInterrupts = 0;
    u8 epRxIntsEnabled = 0xFF;

    bool sofDetected = false;
    u8 commonIntsEnabled = 0x06;

    u16 frameNumber = 0;

    bool commonIntsToINT0 = true;
    bool rxIntsToINT0 = false;
    bool txIntsToINT0 = false;
    bool commonIntsToINT1 = false;
    bool rxIntsToINT1 = true;
    bool txIntsToINT1 = false;
    bool commonIntsToINT2 = false;
    bool rxIntsToINT2 = false;
    bool txIntsToINT2 = true;

    std::atomic<bool> enabled{false};
    u8 epTxEnabled = 0x1;
    u8 epRxEnabled = 0x1;

    u8 index = 0;

    int int0Irq = 0;
    int int1Irq = 0;
    int int2Irq = 0;
    int dmaIntIrq = 0;

    // Endpoints
    USBEndpoint endpoints[USB_NUM_ENDPOINTS];
    // DMA
    u8 dmaInterrupt = 0;
    USBDMAChannel dmaChannels[USB_NUM_DMA_CHANNELS];

    ReplyCallback setupCallback = nullptr;
    std::mutex mutex;
};
