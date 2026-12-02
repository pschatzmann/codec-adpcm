/*
 * ByteWriter (byte stream writer)
 * Adapted from the FFmpeg bytestream functions:
 * copyright (c) 2006 Baptiste Coudurier <baptiste.coudurier@free.fr>
 * Copyright (c) 2012 Aneesh Dogra (lionaneesh) <lionaneesh@gmail.com>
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
 * @brief Writer for a memory buffer. The writer advances the caller's pointer,
 * so it can be combined with direct writes to the same pointer. No bounds
 * checks are done: the caller must provide enough space.
 */
class ByteWriter {
 public:
  explicit ByteWriter(uint8_t *&position) : pos_(position) {}

  void putByte(uint32_t v) { put<1, false>(v); }
  void putLe16(uint32_t v) { put<2, false>(v); }
  void putLe32(uint32_t v) { put<4, false>(v); }

 private:
  uint8_t *&pos_;

  template <int N, bool BigEndian>
  void put(uint32_t v) {
    for (int i = 0; i < N; i++) {
      const int shift = BigEndian ? 8 * (N - 1 - i) : 8 * i;
      pos_[i] = (uint8_t)(v >> shift);
    }
    pos_ += N;
  }
};

}  // namespace adpcm_ffmpeg
