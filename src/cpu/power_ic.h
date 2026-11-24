#pragma once

// The OP-1's power IC on I2C 0x09 (part not confirmed; an LTC3576-class USB
// power manager with an OTG boost fits). R246 writes it two bytes at a time,
// {register, value}, from shadow bytes 0x01DE4F78..7B (registers 0..3). Kept
// here: the four registers, so the USB model can ask whether the 5 V out is on
// (register 1 bit 0, the OTG boost, as Opus 2 beta 5 and kennel's USB host
// switch it) and the log shows the charger (register 3 bit 7 = disabled).
// Reads return the register last addressed (R246 doesn't read it).

#include <atomic>

#include "twi.h"

class PowerIC : public I2CPeripheral {
public:
    explicit PowerIC(u32 address = 0x09);
    u32 Address() const override { return address_; }
    bool Read(u8* buffer, u32 length) override;
    bool Write(const u8* buffer, u32 length) override;
    void Stop() override { pos_ = 0; }

    bool VbusOn() const { return (regs_[1].load(std::memory_order_relaxed) & 0x01) != 0; }
    bool ChargerDisabled() const { return (regs_[3].load(std::memory_order_relaxed) & 0x80) != 0; }
    u8 Reg(int r) const { return regs_[r & 3].load(std::memory_order_relaxed); }

private:
    u32 address_;
    std::atomic<u8> regs_[4];
    u8 cur_ = 0;
    int pos_ = 0;
};
