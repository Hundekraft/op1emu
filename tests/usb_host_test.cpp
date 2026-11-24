// Host mode of the USB model: a PIO host driver's register sequence against the
// scripted USB-MIDI keyboard (usb_host.cpp, usb_host_device.cpp), and device
// mode unchanged without a downstream device.
#include "cpu/usb.h"
#include "cpu/usb_host_device.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

void Require(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

constexpr u32 FADDR = 0x00, POWER = 0x04, INTRTX = 0x08, INTRRX = 0x0C, INTRUSB = 0x18, GLOBAL_CTL = 0x30,
              DEVCTL = 0x100, FIFO0 = 0x80, CSR0 = 0x204, COUNT0 = 0x210, TXCOUNT0 = 0x228;
constexpr u32 EP1 = 0x240, RXMAXP = 0x08, RXCSR = 0x0C, RXCOUNT = 0x10, RXTYPE = 0x1C;

struct Bus {
    USB usb{0xFFC03800};
    uint64_t now = 0;
    bool boost = false;                                  // the power IC's 5 V out
    Bus() {
        usb.BindInterrupt(52, 53, 54, 55, [](int, int) {});
        usb.SetTimeSource([this] { return now; });
        usb.SetVbusSource([this] { return boost; });
    }
    u16 Rd(u32 off) { u16 v = 0; usb.Read(off, &v, 2); return v; }
    void Wr(u32 off, u16 v) { usb.Write(off, &v, 2); }
    void Service() { usb.ProcessWithInterrupt(7); }
    void Fifo0Write(const uint8_t* d, int n) {
        Wr(TXCOUNT0, u16(n));
        for (int i = 0; i < n; i += 2) Wr(FIFO0, u16(d[i] | (i + 1 < n ? d[i + 1] << 8 : 0)));
    }
    int Fifo0Read(uint8_t* d) {
        const int n = Rd(COUNT0);
        for (int i = 0; i < n; i += 2) { u16 w = Rd(FIFO0); d[i] = w & 0xFF; if (i + 1 < n) d[i + 1] = w >> 8; }
        return n;
    }
    // One control transfer, the way a MUSB PIO host driver runs it. Returns IN bytes, -1 on a stall / error.
    int Control(const uint8_t setup[8], uint8_t* in, int max) {
        Fifo0Write(setup, 8);
        Wr(CSR0, 0x0A);                                   // SETUPPKT | TXPKTRDY
        Service();
        u16 c = Rd(CSR0);
        if (c & 0x14) return -1;
        Require(Rd(INTRTX) & 1, "EP0 interrupt after SETUP");
        Wr(INTRTX, 1);
        const int wLength = setup[6] | setup[7] << 8;
        int got = 0;
        if (setup[0] & 0x80) {
            for (;;) {
                Wr(CSR0, 0x20);                           // REQPKT
                Service();
                c = Rd(CSR0);
                if (c & 0x14) return -1;
                Require(c & 1, "IN data RXPKTRDY");
                uint8_t pkt[64];
                const int n = Fifo0Read(pkt);
                Wr(CSR0, 0);                              // clear RXPKTRDY
                for (int i = 0; i < n && got < max; i++) in[got++] = pkt[i];
                if (n < 64 || got >= wLength) break;
            }
            Wr(CSR0, 0x42);                               // STATUSPKT | TXPKTRDY: OUT status
        } else {
            Wr(CSR0, 0x60);                               // STATUSPKT | REQPKT: IN status
            Service();
            Require(Rd(CSR0) & 1, "IN status RXPKTRDY");
            Wr(CSR0, 0);
        }
        Service();
        return got;
    }
};

void DeviceModeUnchanged() {
    Bus b;                                               // no downstream device
    b.Wr(GLOBAL_CTL, 1);
    Require(b.Rd(DEVCTL) == 0, "DEVCTL reads 0 without a host device");
    b.Wr(DEVCTL, 1);
    Require(b.Rd(DEVCTL) == 0, "DEVCTL ignores SESSION without a host device");
    Require(!b.usb.HostActive(), "no host mode");
}

void EnumerateAndNote() {
    Bus b;
    std::string err;
    auto kb = UsbMidiKeyboard::FromScript("attach@1;on@2:0:60:100;off@2:0:60;detach@5", &err);
    Require(kb != nullptr, err.c_str());
    b.usb.SetDownstream(std::move(kb));
    b.Wr(GLOBAL_CTL, 1);
    Require(b.Rd(DEVCTL) == 0x80, "no adapter: B-device, no session");
    b.now = 1000000000ULL;
    Require(b.Rd(DEVCTL) == 0x00, "adapter in, no session: ID grounded");
    b.Wr(DEVCTL, 1);
    Require(b.Rd(DEVCTL) == 0x01, "session with the adapter, no 5 V: A-device, VBUS low, no host mode");
    b.Service();
    Require(!(b.Rd(INTRUSB) & 0x10) && !b.usb.HostActive(), "no 5 V: no CONNECT");
    b.Wr(DEVCTL, 0);
    b.boost = true;                                       // the power IC's reg 1 bit 0
    Require(b.Rd(DEVCTL) == 0x18, "5 V on, no session: VBUS valid");
    b.Wr(DEVCTL, 1);
    Require((b.Rd(DEVCTL) & 0x9D) == 0x1D, "session with the adapter and 5 V: A-device, host mode, VBUS valid");
    b.Service();
    Require(b.Rd(INTRUSB) & 0x10, "CONNECT");
    b.Wr(INTRUSB, 0x10);
    Require(!(b.Rd(INTRUSB) & 0x10), "CONNECT cleared");
    b.Wr(POWER, 0x08); b.Wr(POWER, 0x00);                  // bus reset

    uint8_t buf[256];
    const uint8_t getdev8[8] = {0x80, 0x06, 0x00, 0x01, 0, 0, 8, 0};
    Require(b.Control(getdev8, buf, 8) == 8 && buf[0] == 18 && buf[7] == 64, "device descriptor, 8 bytes at address 0");
    const uint8_t setaddr[8] = {0x00, 0x05, 0x05, 0x00, 0, 0, 0, 0};
    Require(b.Control(setaddr, buf, 0) == 0, "SET_ADDRESS 5");
    Require(b.Control(getdev8, buf, 8) == -1, "address 0 no longer answers");
    b.Wr(FADDR, 5);
    const uint8_t getcfg[8] = {0x80, 0x06, 0x00, 0x02, 0, 0, 0xFF, 0};
    const int n = b.Control(getcfg, buf, sizeof buf);
    Require(n == 101 && buf[1] == 2 && buf[2] == 101, "configuration descriptor, 101 bytes over two IN packets");
    const uint8_t setcfg[8] = {0x00, 0x09, 0x01, 0x00, 0, 0, 0, 0};
    Require(b.Control(setcfg, buf, 0) == 0, "SET_CONFIGURATION 1");
    const uint8_t badreq[8] = {0x80, 0x06, 0x00, 0x07, 0, 0, 8, 0};
    Require(b.Control(badreq, buf, 8) == -1, "unknown descriptor stalls");
    b.Wr(CSR0, 0);

    // bulk IN on hardware EP1 from the keyboard's 0x81
    b.Wr(EP1 + RXMAXP, 64);
    b.Wr(EP1 + RXTYPE, 0x21);                             // bulk, target endpoint 1
    b.Wr(EP1 + RXCSR, 0x20);                              // REQPKT
    b.Service();
    Require(!(b.Rd(EP1 + RXCSR) & 1), "NAK before the note's time");
    b.now = 2000000000ULL;
    b.Service();
    Require(b.Rd(EP1 + RXCSR) & 1, "RXPKTRDY with the notes");
    Require(b.Rd(INTRRX) & 2, "INTRRX bit 1");
    Require(b.Rd(EP1 + RXCOUNT) == 8, "two USB-MIDI packets");
    u16 w[4];
    for (auto& x : w) x = b.Rd(0x88);                     // EP1 FIFO
    Require(w[0] == 0x9009 && w[1] == 0x643C && w[2] == 0x8008 && w[3] == 0x403C, "note on / off packets");
    b.Wr(EP1 + RXCSR, 0x20);                              // clear RXPKTRDY, next IN
    b.Service();
    Require(!(b.Rd(EP1 + RXCSR) & 1), "NAK when nothing is left");

    b.boost = false;                                      // the 5 V fails under host mode
    b.Service();
    Require(b.Rd(INTRUSB) & 0x80, "VBUSERROR when the 5 V goes");
    Require(b.Rd(INTRUSB) & 0x20, "and DISCONNECT");
    Require(!b.usb.HostActive(), "no host mode without 5 V");
    b.Wr(INTRUSB, 0xA0);
    b.boost = true;
    b.Service();
    Require(b.Rd(INTRUSB) & 0x10, "5 V back: CONNECT again");
    b.Wr(INTRUSB, 0x10);

    b.now = 5000000000ULL;
    b.Service();
    Require(b.Rd(INTRUSB) & 0x20, "DISCONNECT at detach");
    Require(b.Rd(DEVCTL) & 0x80, "adapter out: B-device again");
    Require(!b.usb.HostActive(), "host mode ends");
}

}  // namespace

int main() {
    DeviceModeUnchanged();
    EnumerateAndNote();
    std::puts("usb_host_test: ok");
    return 0;
}
