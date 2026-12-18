#pragma once

// A device plugged into the OP-1 through an OTG adapter, for the controller's
// host mode (usb.cpp). The USB model plays the bus: it hands this device the
// setup packets, IN tokens and OUT data the guest's host driver sends.

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "usb.h"

class UsbDownstreamDevice {
public:
    virtual ~UsbDownstreamDevice() {}
    // The OTG adapter is in (ID grounded) at guest time nowNs.
    virtual bool AdapterIn(uint64_t nowNs) const = 0;
    // A device sits behind the adapter at guest time nowNs.
    virtual bool Attached(uint64_t nowNs) const = 0;
    // Bus reset: address 0, unconfigured.
    virtual void Reset() = 0;
    // A whole control transfer. `out` is the OUT data stage. Returns false
    // for a STALL; `in` gets the IN data (up to wLength).
    virtual bool Control(const USBSetupBytes& setup, const std::vector<uint8_t>& out, std::vector<uint8_t>& in) = 0;
    // An IN token on endpoint ep: false is a NAK; else `data` (up to maxp bytes).
    virtual bool In(int ep, std::size_t maxp, uint64_t nowNs, std::vector<uint8_t>& data) = 0;
    // An OUT packet on endpoint ep at guest time nowNs: false is a NAK.
    virtual bool Out(int ep, const uint8_t* data, std::size_t length, uint64_t nowNs) = 0;
    virtual uint8_t Address() const = 0;
    // SET_ADDRESS's status stage is done: the device answers at `address` from now on.
    virtual void SetAddress(uint8_t address) = 0;
};

// A class-compliant USB-MIDI keyboard (one MIDIStreaming interface, bulk IN
// 0x81 and OUT 0x01, 64 bytes). Script, guest seconds, ';'-separated:
//   attach@T             adapter and keyboard in at T
//   detach@T             both out at T
//   on@T:CH:NOTE:VEL     note on (CH 0..15)
//   off@T:CH:NOTE        note off
//   cc@T:CH:CC:VAL       control change
// e.g. OP1EMU_USBHOST_MIDI="attach@4;on@8:0:60:100;off@8.5:0:60;detach@12"
// What the OP-1 sends it on 0x01 is kept (Received) and, with OP1EMU_USBHOST_MIDI_OUT=PATH, written to PATH one
// line per USB-MIDI packet: guest seconds, the four bytes in hex, the message ("12.345678 09 90 3c 64 note-on ch1 60 100").
class UsbMidiKeyboard : public UsbDownstreamDevice {
public:
    // nullptr when the script has an error (the message goes to `error`).
    static std::unique_ptr<UsbMidiKeyboard> FromScript(const std::string& script, std::string* error);

    bool AdapterIn(uint64_t nowNs) const override { return Attached(nowNs); }
    bool Attached(uint64_t nowNs) const override;
    void Reset() override;
    bool Control(const USBSetupBytes& setup, const std::vector<uint8_t>& out, std::vector<uint8_t>& in) override;
    bool In(int ep, std::size_t maxp, uint64_t nowNs, std::vector<uint8_t>& data) override;
    bool Out(int ep, const uint8_t* data, std::size_t length, uint64_t nowNs) override;
    uint8_t Address() const override { return address_; }
    void SetAddress(uint8_t address) override { address_ = address; }

    uint8_t Configuration() const { return config_; }
    std::size_t PacketsSent() const { return next_; }
    struct OutPacket { uint64_t ns; uint8_t packet[4]; };
    const std::vector<OutPacket>& Received() const { return received_; }
    // Each OUT packet's USB-MIDI packets as text lines into `path` (false: it can't be opened).
    bool SetOutLog(const std::string& path);
    static std::string Describe(const uint8_t packet[4]);
    static const std::vector<uint8_t>& DeviceDescriptor();
    static const std::vector<uint8_t>& ConfigDescriptor();

private:
    struct Event { uint64_t ns; uint8_t packet[4]; };
    uint64_t attachNs_ = UINT64_MAX;
    uint64_t detachNs_ = UINT64_MAX;
    std::vector<Event> events_;          // sorted by time
    std::size_t next_ = 0;               // the next event to send
    uint8_t address_ = 0;
    uint8_t config_ = 0;
    std::vector<OutPacket> received_;
    std::FILE* outLog_ = nullptr;
public:
    ~UsbMidiKeyboard() override { if (outLog_) std::fclose(outLog_); }
};

// The device OP1EMU_USBHOST_MIDI describes, or nullptr when it is unset (or wrong: logged).
std::unique_ptr<UsbDownstreamDevice> UsbDownstreamFromEnv();
