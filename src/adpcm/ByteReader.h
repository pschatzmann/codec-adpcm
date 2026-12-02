/*
 * ByteReader (bounds checked byte stream reader)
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
#include <stdio.h>
#include <string.h>

#include "adpcm.h"
#include "assert.h"
#include "config-adpcm.h"

namespace adpcm_ffmpeg {

/// Big or little endian load of N bytes (N = 1, 2, 3 or 4)
template <int N>
inline uint32_t loadBigEndian(const uint8_t *p) {
  uint32_t v = 0;
  for (int i = 0; i < N; i++) v = (v << 8) | p[i];
  return v;
}

template <int N>
inline uint32_t loadLittleEndian(const uint8_t *p) {
  uint32_t v = 0;
  for (int i = N - 1; i >= 0; i--) v = (v << 8) | p[i];
  return v;
}

/**
 * @brief Bounds checked reader for a memory buffer. Reads past the end return
 * 0 and move the position to the end. The "U" (unchecked) variants do not
 * check the remaining size and must only be used after bytesLeft() was tested.
 */
class ByteReader {
 public:
  ByteReader() = default;

  ByteReader(const uint8_t *buf, int buf_size) { init(buf, buf_size); }

  void init(const uint8_t *buf, int buf_size) {
    av_assert(buf_size >= 0);
    buffer_ = buf;
    start_ = buf;
    end_ = buf + buf_size;
  }

  /// number of bytes between the current position and the end
  int bytesLeft() const { return (int)(end_ - buffer_); }
  /// current position relative to the start of the buffer
  int tell() const { return (int)(buffer_ - start_); }
  /// total size of the buffer
  int size() const { return (int)(end_ - start_); }

  /// skips up to size bytes (stops at the end of the buffer)
  void skip(unsigned int size) { buffer_ += FFMIN(end_ - buffer_, size); }
  /// skips size bytes without checking the buffer end
  void skipUnchecked(unsigned int size) { buffer_ += size; }

  /// moves the position; returns the new position or an error code
  int seek(int offset, int whence) {
    switch (whence) {
      case SEEK_CUR:
        offset = av_clip(offset, -(buffer_ - start_), end_ - buffer_);
        buffer_ += offset;
        break;
      case SEEK_END:
        offset = av_clip(offset, -(end_ - start_), 0);
        buffer_ = end_ + offset;
        break;
      case SEEK_SET:
        offset = av_clip(offset, 0, end_ - start_);
        buffer_ = start_ + offset;
        break;
      default:
        return AVERROR(AVERROR_INVALID);
    }
    return tell();
  }

  // ---- unchecked reads: advance the position by the size of the value ----
  uint32_t getByteUnchecked() { return read<1, false>(); }
  uint32_t getLe16Unchecked() { return read<2, false>(); }
  uint32_t getBe16Unchecked() { return read<2, true>(); }
  uint32_t getLe32Unchecked() { return read<4, false>(); }
  uint32_t getBe32Unchecked() { return read<4, true>(); }

  // ---- checked reads: return 0 and move to the end if the value is cut ----
  uint32_t getByte() { return readChecked<1, false>(); }
  uint32_t getLe16() { return readChecked<2, false>(); }
  uint32_t getBe16() { return readChecked<2, true>(); }
  uint32_t getLe32() { return readChecked<4, false>(); }
  uint32_t getBe32() { return readChecked<4, true>(); }

 private:
  const uint8_t *buffer_ = nullptr;
  const uint8_t *start_ = nullptr;
  const uint8_t *end_ = nullptr;

  template <int N, bool BigEndian>
  uint32_t read() {
    const uint32_t v = BigEndian ? loadBigEndian<N>(buffer_)
                                 : loadLittleEndian<N>(buffer_);
    buffer_ += N;
    return v;
  }

  template <int N, bool BigEndian>
  uint32_t readChecked() {
    if (end_ - buffer_ < N) {
      buffer_ = end_;
      return 0;
    }
    return read<N, BigEndian>();
  }
};

}  // namespace adpcm_ffmpeg
