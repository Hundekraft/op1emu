#include "usb_host_device.h"

#include <algorithm>
#include <cstdlib>
#include <sstream>

#include "utils/log.h"

namespace {

// pid.codes test VID/PID: not a real product.
const std::vector<uint8_t> kDevice = {
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40,  // USB 2.0, class at the interfaces, EP0 64
    0x09, 0x12, 0x01, 0x00, 0x00, 0x01,              // 1209:0001, bcdDevice 1.00
    0x01, 0x02, 0x00, 0x01,                          // strings 1, 2, no serial; one configuration
};

// Audio class 1.0 + MIDIStreaming, as a USB-MIDI keyboard presents it (USB-MIDI 1.0 appendix B).
const std::vector<uint8_t> kConfig = {
    0x09, 0x02, 0x65, 0x00, 0x02, 0x01, 0x00, 0x80, 0x32,  // 101 bytes, 2 interfaces, bus powered, 100 mA
    0x09, 0x04, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,  // interface 0: AudioControl
    0x09, 0x24, 0x01, 0x00, 0x01, 0x09, 0x00, 0x01, 0x01,  // AC header, one streaming interface (1)
    0x09, 0x04, 0x01, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00,  // interface 1: MIDIStreaming, 2 endpoints
    0x07, 0x24, 0x01, 0x00, 0x01, 0x41, 0x00,              // MS header, 65 bytes
    0x06, 0x24, 0x02, 0x01, 0x01, 0x00,                    // MIDI IN jack, embedded, id 1
    0x06, 0x24, 0x02, 0x02, 0x02, 0x00,                    // MIDI IN jack, external, id 2
    0x09, 0x24, 0x03, 0x01, 0x03, 0x01, 0x02, 0x01, 0x00,  // MIDI OUT jack, embedded, id 3, from 2
    0x09, 0x24, 0x03, 0x02, 0x04, 0x01, 0x01, 0x01, 0x00,  // MIDI OUT jack, external, id 4, from 1
    0x09, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00,  // EP 0x01 bulk OUT 64
    0x05, 0x25, 0x01, 0x01, 0x01,                          // MS bulk endpoint: jack 1
    0x09, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00,  // EP 0x81 bulk IN 64
    0x05, 0x25, 0x01, 0x01, 0x03,                          // MS bulk endpoint: jack 3
};

std::vector<uint8_t> StringDescriptor(const char* text) {
    std::vector<uint8_t> d = {0, 0x03};
    for (const char* p = text; *p; p++) { d.push_back(uint8_t(*p)); d.push_back(0); }
    d[0] = uint8_t(d.size());
    return d;
}

bool ParseNs(const std::string& s, uint64_t* ns) {
    char* end = nullptr;
    const double sec = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end || sec < 0) return false;
    *ns = uint64_t(sec * 1e9);
    return true;
}

}  // namespace

const std::vector<uint8_t>& UsbMidiKeyboard::DeviceDescriptor() { return kDevice; }
const std::vector<uint8_t>& UsbMidiKeyboard::ConfigDescriptor() { return kConfig; }

std::unique_ptr<UsbMidiKeyboard> UsbMidiKeyboard::FromScript(const std::string& script, std::string* error) {
    auto kb = std::make_unique<UsbMidiKeyboard>();
    std::stringstream items(script);
    std::string item;
    auto fail = [&](const std::string& why) {
        if (error) *error = "'" + item + "': " + why;
        return nullptr;
    };
    while (std::getline(items, item, ';')) {
        if (item.empty()) continue;
        const auto at = item.find('@');
        if (at == std::string::npos) return fail("no @time");
        const std::string verb = item.substr(0, at);
        std::vector<std::string> f;
        std::stringstream fields(item.substr(at + 1));
        for (std::string x; std::getline(fields, x, ':');) f.push_back(x);
        uint64_t ns = 0;
        if (f.empty() || !ParseNs(f[0], &ns)) return fail("bad time");
        std::vector<int> n;
        for (std::size_t i = 1; i < f.size(); i++) n.push_back(std::atoi(f[i].c_str()));
        if (verb == "attach" && n.empty()) { kb->attachNs_ = ns; continue; }
        if (verb == "detach" && n.empty()) { kb->detachNs_ = ns; continue; }
        Event e{ns, {0, 0, 0, 0}};
        if (verb == "on" && n.size() == 3) {
            e.packet[0] = 0x09; e.packet[1] = uint8_t(0x90 | (n[0] & 15)); e.packet[2] = uint8_t(n[1] & 127); e.packet[3] = uint8_t(n[2] & 127);
        } else if (verb == "off" && n.size() == 2) {
            e.packet[0] = 0x08; e.packet[1] = uint8_t(0x80 | (n[0] & 15)); e.packet[2] = uint8_t(n[1] & 127); e.packet[3] = 0x40;
        } else if (verb == "cc" && n.size() == 3) {
            e.packet[0] = 0x0B; e.packet[1] = uint8_t(0xB0 | (n[0] & 15)); e.packet[2] = uint8_t(n[1] & 127); e.packet[3] = uint8_t(n[2] & 127);
        } else {
            return fail("unknown event");
        }
        kb->events_.push_back(e);
    }
    std::stable_sort(kb->events_.begin(), kb->events_.end(), [](const Event& a, const Event& b) { return a.ns < b.ns; });
    return kb;
}

bool UsbMidiKeyboard::Attached(uint64_t nowNs) const { return nowNs >= attachNs_ && nowNs < detachNs_; }

void UsbMidiKeyboard::Reset() {
    address_ = 0;
    config_ = 0;
}

bool UsbMidiKeyboard::Control(const USBSetupBytes& s, const std::vector<uint8_t>& out, std::vector<uint8_t>& in) {
    (void)out;
    in.clear();
    const std::vector<uint8_t>* d = nullptr;
    std::vector<uint8_t> str;
    switch (s.bRequest) {
    case 0x06:  // GET_DESCRIPTOR
        if (s.bmRequestType != 0x80) return false;
        switch (s.wValue >> 8) {
        case 1: d = &kDevice; break;
        case 2: if ((s.wValue & 0xFF) != 0) return false; d = &kConfig; break;
        case 3:
            if ((s.wValue & 0xFF) == 0) str = {0x04, 0x03, 0x09, 0x04};
            else if ((s.wValue & 0xFF) == 1) str = StringDescriptor("op1emu");
            else if ((s.wValue & 0xFF) == 2) str = StringDescriptor("Test Keys");
            else return false;
            d = &str;
            break;
        default: return false;
        }
        in.assign(d->begin(), d->begin() + std::min<std::size_t>(d->size(), s.wLength));
        return true;
    case 0x05:  // SET_ADDRESS: takes effect after the status stage (the USB model applies it)
        return s.bmRequestType == 0x00 && s.wValue < 128;
    case 0x09:  // SET_CONFIGURATION
        if (s.bmRequestType != 0x00 || s.wValue > 1) return false;
        config_ = uint8_t(s.wValue);
        return true;
    case 0x08:  // GET_CONFIGURATION
        if (s.bmRequestType != 0x80) return false;
        in.push_back(config_);
        return true;
    case 0x0B:  // SET_INTERFACE: alternate 0 only
        return s.bmRequestType == 0x01 && s.wValue == 0;
    case 0x00:  // GET_STATUS
        in = {0, 0};
        return true;
    default:
        return false;
    }
}

bool UsbMidiKeyboard::In(int ep, std::size_t maxp, uint64_t nowNs, std::vector<uint8_t>& data) {
    data.clear();
    if (ep != 1 || config_ == 0) return false;
    // A keyboard keeps no backlog: notes played while no host polled (before enumeration) are gone.
    while (next_ < events_.size() && events_[next_].ns + 100000000ULL < nowNs) next_++;
    while (next_ < events_.size() && events_[next_].ns <= nowNs && data.size() + 4 <= maxp) {
        data.insert(data.end(), events_[next_].packet, events_[next_].packet + 4);
        next_++;
    }
    return !data.empty();
}

std::string UsbMidiKeyboard::Describe(const uint8_t p[4]) {
    static const char* const kReal[8] = {"clock", "tick", "start", "continue", "stop", "undefined", "active-sensing", "reset"};
    const int cin = p[0] & 15, st = p[1], ch = (st & 15) + 1;
    char t[64];
    if (cin >= 0x8 && cin <= 0xE && (st >> 4) == cin) {
        switch (cin) {
        case 0x8: std::snprintf(t, sizeof t, "note-off ch%d %d %d", ch, p[2], p[3]); break;
        case 0x9: std::snprintf(t, sizeof t, "%s ch%d %d %d", p[3] ? "note-on" : "note-off", ch, p[2], p[3]); break;
        case 0xA: std::snprintf(t, sizeof t, "poly-pressure ch%d %d %d", ch, p[2], p[3]); break;
        case 0xB: std::snprintf(t, sizeof t, "cc ch%d %d %d", ch, p[2], p[3]); break;
        case 0xC: std::snprintf(t, sizeof t, "program ch%d %d", ch, p[2]); break;
        case 0xD: std::snprintf(t, sizeof t, "pressure ch%d %d", ch, p[2]); break;
        default: std::snprintf(t, sizeof t, "pitch-bend ch%d %d", ch, (p[2] | p[3] << 7) - 8192); break;
        }
    } else if (cin == 0xF && st >= 0xF8) {
        std::snprintf(t, sizeof t, "%s", kReal[st - 0xF8]);
    } else if (cin == 0x3 && st == 0xF2) {
        std::snprintf(t, sizeof t, "song-position %d", p[2] | p[3] << 7);
    } else {
        std::snprintf(t, sizeof t, "other");
    }
    return t;
}

bool UsbMidiKeyboard::SetOutLog(const std::string& path) {
    if (outLog_) std::fclose(outLog_);
    outLog_ = std::fopen(path.c_str(), "w");
    return outLog_ != nullptr;
}

// What the OP-1 sends: kept and logged, never NAKed once configured (a keyboard's synth takes it all).
bool UsbMidiKeyboard::Out(int ep, const uint8_t* data, std::size_t length, uint64_t nowNs) {
    if (ep != 1 || config_ == 0) return false;
    for (std::size_t i = 0; i + 4 <= length; i += 4) {
        const uint8_t* p = data + i;
        if (!p[0] && !p[1] && !p[2] && !p[3]) continue;          // padding
        OutPacket o{nowNs, {p[0], p[1], p[2], p[3]}};
        received_.push_back(o);
        if (outLog_) {
            std::fprintf(outLog_, "%.6f %02x %02x %02x %02x %s\n", double(nowNs) / 1e9, p[0], p[1], p[2], p[3],
                         Describe(p).c_str());
            std::fflush(outLog_);
        }
    }
    return true;
}

std::unique_ptr<UsbDownstreamDevice> UsbDownstreamFromEnv() {
    const char* script = std::getenv("OP1EMU_USBHOST_MIDI");
    if (!script || !*script) return nullptr;
    std::string error;
    auto kb = UsbMidiKeyboard::FromScript(script, &error);
    if (!kb) {
        LogError("OP1EMU_USBHOST_MIDI: %s", error.c_str());
        return nullptr;
    }
    LogInfo("OP1EMU_USBHOST_MIDI: a USB-MIDI keyboard behind an OTG adapter");
    const char* out = std::getenv("OP1EMU_USBHOST_MIDI_OUT");
    if (out && *out) {
        if (kb->SetOutLog(out)) LogInfo("OP1EMU_USBHOST_MIDI_OUT: what the OP-1 sends the keyboard goes to %s", out);
        else LogError("OP1EMU_USBHOST_MIDI_OUT: can't write %s", out);
    }
    return kb;
}
