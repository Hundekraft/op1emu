#include "power_ic.h"

#include "utils/log.h"

PowerIC::PowerIC(u32 address) : address_(address) {
    for (auto& r : regs_) r.store(0);
}

bool PowerIC::Read(u8* buffer, u32 length) {
    for (u32 i = 0; i < length; i++) buffer[i] = regs_[cur_ & 3].load();
    return true;
}

bool PowerIC::Write(const u8* buffer, u32 length) {
    for (u32 i = 0; i < length; i++, pos_++) {
        if (pos_ == 0) { cur_ = buffer[i]; continue; }
        const int r = cur_ & 3;
        const u8 old = regs_[r].exchange(buffer[i]);
        if (r == 1 && ((old ^ buffer[i]) & 0x01)) LogInfo("power IC: 5 V out %s", (buffer[i] & 0x01) ? "on" : "off");
        if (r == 3 && ((old ^ buffer[i]) & 0x80)) LogInfo("power IC: charger %s", (buffer[i] & 0x80) ? "disabled" : "enabled");
    }
    return true;
}
