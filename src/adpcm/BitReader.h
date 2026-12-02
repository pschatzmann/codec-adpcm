/*
 * Bit reader (little endian bit order)
 * Adapted from the FFmpeg get_bits functions:
 * Copyright (c) 2000, 2001 Fabrice Bellard
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#pragma once

#include <stdint.h>

#include "adpcm.h"
#include "assert.h"
#include "config-adpcm.h"

namespace adpcm_ffmpeg {

/**
 * @brief Reads bits from a buffer. Bits are taken from the least significant
 * bit of each byte first, the first bit read is the lowest bit of the value.
 * Bits past the end of the buffer read as zero.
 */
class BitReader {
 public:
  BitReader() = default;

  BitReader(const uint8_t *buffer, int bit_size) { init(buffer, bit_size); }

  /// Initializes the reader for bit_size bits; returns AVERROR_INVALIDDATA if
  /// the size is invalid
  int init(const uint8_t *buffer, int bit_size) {
    int ret = 0;
    if (bit_size < 0 || !buffer) {
      bit_size = 0;
      buffer = nullptr;
      ret = AVERROR_INVALIDDATA;
    }
    buffer_ = buffer;
    size_in_bits_ = bit_size;
    byte_size_ = (bit_size + 7) >> 3;
    pos_ = 0;
    return ret;
  }

  /// Initializes the reader for byte_size bytes
  int initBytes(const uint8_t *buffer, int byte_size) {
    if (byte_size > INT32_MAX / 8 || byte_size < 0) byte_size = -1;
    return init(buffer, byte_size * 8);
  }

  /// number of bits consumed so far
  int bitsCount() const { return pos_; }

  /// number of bits that are still available
  int bitsLeft() const { return size_in_bits_ - pos_; }

  /// Reads n bits (0 to 32)
  uint32_t read(int n) {
    av_assert(n >= 0 && n <= 32);
    uint32_t v = 0;
    for (int k = 0; k < n; k++) {
      v |= (uint32_t)bit(pos_) << k;
      pos_++;
    }
    return v;
  }

  /// Reads n bits and sign extends them (0 to 31)
  int32_t readSigned(int n) {
    av_assert(n >= 0 && n <= 31);
    if (n == 0) return 0;
    uint32_t v = read(n);
    if (v & ((uint32_t)1 << (n - 1))) return (int32_t)(v - ((uint32_t)1 << n));
    return (int32_t)v;
  }

  /// Skips n bits
  void skip(int n) { pos_ += n; }

 private:
  const uint8_t *buffer_ = nullptr;
  int size_in_bits_ = 0;
  int byte_size_ = 0;
  int pos_ = 0;

  int bit(int index) const {
    const int byte = index >> 3;
    if (byte >= byte_size_) return 0;
    return (buffer_[byte] >> (index & 7)) & 1;
  }
};

}  // namespace adpcm_ffmpeg
