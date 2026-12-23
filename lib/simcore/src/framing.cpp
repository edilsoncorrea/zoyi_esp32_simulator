#include "framing.hpp"

namespace sim {

WebSocketReader::Event WebSocketReader::feed(uint8_t byte) {
    // Steps: 0 opcode, 1 length, 2..9 extended length, 10..13 mask, 14 payload.
    if (step_ == 0) {
        opcode_ = byte & 0x0F;
        if (byte & 0x70) return Event::Error; // no extension was negotiated
        payload_.clear();
        step_ = 1;
        return Event::None;
    }
    if (step_ == 1) {
        if (!(byte & 0x80)) return Event::Error; // clients must mask
        length_ = byte & 0x7F;
        lengthBytes_ = length_ == 126 ? 2 : length_ == 127 ? 8 : 0;
        if (lengthBytes_) length_ = 0;
        step_ = lengthBytes_ ? 2 : 10;
        return Event::None;
    }
    if (step_ < 10) {
        length_ = length_ << 8 | byte;
        if (++step_ == 2 + lengthBytes_) step_ = 10;
        return step_ == 10 && length_ > kLimit ? Event::Error : Event::None;
    }
    if (step_ < 14) {
        mask_[step_++ - 10] = byte;
        if (step_ < 14 || length_) return Event::None;
    } else {
        payload_ += char(byte ^ mask_[payload_.size() & 3]);
        if (payload_.size() < length_) return Event::None;
    }
    step_ = 0;
    if (opcode_ == 8) return Event::Close;
    if (opcode_ == 9) return Event::Ping;
    return opcode_ <= 2 ? Event::Data : Event::None; // pongs are ignored
}

size_t webSocketHeader(uint8_t opcode, size_t length, uint8_t (&out)[10]) {
    out[0] = uint8_t(0x80 | opcode);
    if (length < 126) { out[1] = uint8_t(length); return 2; }
    if (length < 65536) { out[1] = 126; out[2] = uint8_t(length >> 8); out[3] = uint8_t(length); return 4; }
    out[1] = 127;
    for (int i = 0; i < 8; ++i) out[2 + i] = uint8_t(uint64_t(length) >> (56 - 8 * i));
    return 10;
}

} // namespace sim
