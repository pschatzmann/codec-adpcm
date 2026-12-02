/*
 * Bit writer (little endian bit order by default, or most significant bit
 * first with setMsbFirst)
 * Adapted from the FFmpeg put_bits functions:
 * Copyright (c) 2000, 2001 Fabrice Bellard
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#pragma once

#include <stdint.h>

#include "config-adpcm.h"

namespace adpcm_ffmpeg {

/**
 * @brief Writes bits into a buffer. By default the first bit written is the
 * least significant bit of the first byte. With setMsbFirst(true) the first bit
 * written is the most significant bit of the first byte. Call flush() to store
 * a partial last byte. Writes beyond the buffer size are dropped.
 */
class BitWriter {
 public:
  BitWriter(uint8_t *buffer, int buffer_size)
      : buffer_(buffer), buffer_size_(buffer_size < 0 ? 0 : buffer_size) {}

  /// Selects the bit order used by put(); call before writing
  void setMsbFirst(bool msb) { msb_ = msb; }

  /// writes the low n bits of value (0 to 32)
  void put(int n, uint32_t value) {
    if (msb_) {
      for (int k = n - 1; k >= 0; k--) {
        acc_ = (acc_ << 1) | ((value >> k) & 1);
        if (++bits_ == 8) {
          storeByte((uint8_t)acc_);
          acc_ = 0;
          bits_ = 0;
        }
      }
      return;
    }
    const uint64_t mask = n >= 32 ? 0xFFFFFFFFull : ((1ull << n) - 1);
    acc_ |= ((uint64_t)value & mask) << bits_;
    bits_ += n;
    while (bits_ >= 8) {
      storeByte((uint8_t)acc_);
      acc_ >>= 8;
      bits_ -= 8;
    }
  }

  /// writes the low n bits of a signed value (two's complement, 0 to 31)
  void putSigned(int n, int32_t value) {
    put(n, (uint32_t)value);
  }

  /// stores the pending bits as a final, zero padded byte
  void flush() {
    if (bits_ > 0)
      storeByte(msb_ ? (uint8_t)(acc_ << (8 - bits_)) : (uint8_t)acc_);
    acc_ = 0;
    bits_ = 0;
  }

  /// number of bytes stored so far
  int bytesWritten() const { return pos_; }

 private:
  uint8_t *buffer_;
  int buffer_size_;
  int pos_ = 0;
  uint64_t acc_ = 0;
  int bits_ = 0;
  bool msb_ = false;

  void storeByte(uint8_t v) {
    if (pos_ < buffer_size_) buffer_[pos_] = v;
    pos_++;
  }
};

}  // namespace adpcm_ffmpeg
