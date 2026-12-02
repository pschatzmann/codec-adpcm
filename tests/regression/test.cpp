/**
 * Regression tests for memory safety and lifecycle issues in the ADPCM
 * wrapper layer. Build with sanitizers to get the full value:
 *   cmake -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -g" ...
 * Exit code is non-zero if any check fails.
 */

#include <math.h>
#include <stdio.h>
#include <utility>
#include "ADPCM.h"
#include "ADPCMVector.h"

using namespace adpcm_ffmpeg;

static int failures = 0;

#define CHECK(cond)                                                \
  do {                                                             \
    if (!(cond)) {                                                 \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      failures++;                                                  \
    }                                                              \
  } while (0)

// every codec that has both an encoder and a decoder, with the parameters
// the codec accepts
struct CodecCase {
  AVCodecID id;
  int sampleRate;
  int maxChannels;
};
static const CodecCase roundtrip_codecs[] = {
    {AV_CODEC_ID_ADPCM_IMA_WAV, 44100, 2}, {AV_CODEC_ID_ADPCM_IMA_SSI, 44100, 2},
    {AV_CODEC_ID_ADPCM_IMA_ALP, 44100, 2}, {AV_CODEC_ID_ADPCM_MS, 44100, 2},
    {AV_CODEC_ID_ADPCM_SWF, 44100, 2},     {AV_CODEC_ID_ADPCM_YAMAHA, 44100, 2},
    {AV_CODEC_ID_ADPCM_IMA_APM, 22050, 2}, {AV_CODEC_ID_ADPCM_IMA_AMV, 22050, 1},
    {AV_CODEC_ID_ADPCM_ARGO, 44100, 2},    {AV_CODEC_ID_ADPCM_IMA_WS, 44100, 2},
    {AV_CODEC_ID_ADPCM_PSX, 44100, 2},     {AV_CODEC_ID_ADPCM_IMA_DK4, 44100, 2},
    {AV_CODEC_ID_ADPCM_AICA, 44100, 2},    {AV_CODEC_ID_ADPCM_IMA_OKI, 44100, 2},
};

// Issue 1 + 3: decoder lifecycle; the temporary encoder is deleted through a
// base pointer, and codecs without an encoder must fail cleanly.
static void testDecoderBeginWithoutEncoder() {
  ADPCMDecoder *d = ADPCMDecoderFactory::create(AV_CODEC_ID_ADPCM_XA);
  CHECK(d != nullptr);
  if (d) {
    CHECK(d->begin(44100, 2) == false);
    delete d;
  }
}

// Issue 2 + 3: re-begin with a different channel count reallocates the nested
// per-channel vectors.
static void testDecoderRebegin() {
  ADPCMDecoder *d = ADPCMDecoderFactory::create(AV_CODEC_ID_ADPCM_MS);
  CHECK(d != nullptr);
  if (!d) return;
  CHECK(d->begin(44100, 1));
  d->end();
  CHECK(d->begin(44100, 2));
  d->end();
  CHECK(d->begin(44100, 1));
  d->end();
  delete d;
}

// Issues 1 + 2: round trip for every codec, mono and stereo.
static void testRoundTrip(const CodecCase &c, int channels) {
  ADPCMEncoder *e = ADPCMEncoderFactory::create(c.id);
  ADPCMDecoder *d = ADPCMDecoderFactory::create(c.id);
  CHECK(e != nullptr);
  CHECK(d != nullptr);
  if (!e || !d) {
    delete e;
    delete d;
    return;
  }
  CHECK(e->begin(c.sampleRate, channels));
  CHECK(d->begin(c.sampleRate, channels));

  // one encode() call consumes exactly one codec frame
  const int samples = e->frameSize() * channels;
  static int16_t pcm[16384];
  CHECK(samples > 0 && samples <= (int)(sizeof(pcm) / sizeof(pcm[0])));
  if (samples <= 0 || samples > (int)(sizeof(pcm) / sizeof(pcm[0]))) {
    e->end();
    d->end();
    delete e;
    delete d;
    return;
  }
  for (int i = 0; i < samples; i++) {
    pcm[i] = (int16_t)((i * 97) % 4000 - 2000);
  }

  // encode and decode a few packets to exercise the reuse path
  for (int round = 0; round < 3; round++) {
    AVPacket &packet = e->encode(pcm, samples);
    CHECK(packet.size > 0);
    AVFrame &frame = d->decode(packet.data, packet.size);
    CHECK(frame.nb_samples > 0);
  }

  e->end();
  d->end();
  delete e;
  delete d;
}

// Issue 6: copy/move semantics of ADPCMVector.
static void testVectorSemantics() {
  ADPCMVector<int> src;
  for (int i = 0; i < 10; i++) src.push_back(i);

  const ADPCMVector<int> &csrc = src;
  ADPCMVector<int> copy(csrc);  // copy from a const object
  CHECK(copy.size() == 10);
  CHECK(copy[9] == 9);
  CHECK(csrc[3] == 3);

  ADPCMVector<int> assigned;
  assigned = csrc;  // copy assignment from a const object
  CHECK(assigned.size() == 10);

  // self move-assignment must not lose data
  ADPCMVector<int> &alias = copy;
  copy = std::move(alias);
  CHECK(copy.size() == 10);
  CHECK(copy[5] == 5);

  // nested vectors survive reallocation with their contents intact
  ADPCMVector<ADPCMVector<int16_t>> nested;
  nested.resize(2);
  nested[0].resize(4);
  nested[1].resize(4);
  nested[0][0] = 11;
  nested[1][3] = 33;
  nested.resize(8);  // forces reallocation with copy
  CHECK(nested.size() == 8);
  CHECK(nested[0].size() == 4);
  CHECK(nested[0][0] == 11);
  CHECK(nested[1][3] == 33);
  CHECK(nested[7].size() == 0);
}

// SWF stores its 2-bit format field in the bitstream's first bits; the decoder
// must derive the packet's sample count from the same bit order the encoder
// uses. A wrong count is either rejected or decoded at the wrong length.
static void testSwfRoundTrip(int channels) {
  ADPCMEncoder *e = ADPCMEncoderFactory::create(AV_CODEC_ID_ADPCM_SWF);
  ADPCMDecoder *d = ADPCMDecoderFactory::create(AV_CODEC_ID_ADPCM_SWF);
  CHECK(e && d);
  if (!e || !d) {
    delete e;
    delete d;
    return;
  }
  CHECK(e->begin(44100, channels));
  CHECK(d->begin(44100, channels));
  const int fs = e->frameSize();
  static int16_t pcm[16384];
  double sig = 0, err = 0;
  for (int frame = 0; frame < 5; frame++) {
    for (int i = 0; i < fs * channels; i++) {
      pcm[i] = (int16_t)(20000 * sin((frame * fs + i / channels) * 0.02 *
                                     (1 + i % channels)));
    }
    AVPacket &packet = e->encode(pcm, fs * channels);
    AVFrame &frame_out = d->decode(packet.data, packet.size);
    CHECK(frame_out.nb_samples == fs);
    if (frame_out.nb_samples != fs) continue;
    int16_t *out = (int16_t *)frame_out.data[0];
    for (int i = 0; i < fs * channels; i++) {
      double a = pcm[i], b = out[i];
      sig += a * a;
      err += (a - b) * (a - b);
    }
  }
  double snr = 10 * log10(sig / (err + 1e-9));
  CHECK(snr > 30.0);
  e->end();
  d->end();
  delete e;
  delete d;
}

// Encodes a sine wave, decodes it and checks the frame sizes and the SNR.
// Used for encoders whose output must match their decoder closely.
static void testQuality(AVCodecID id, int rate, int channels, double min_snr,
                        int trellis = 0) {
  ADPCMEncoder *e = ADPCMEncoderFactory::create(id);
  ADPCMDecoder *d = ADPCMDecoderFactory::create(id);
  CHECK(e && d);
  if (!e || !d) {
    delete e;
    delete d;
    return;
  }
  e->ctx().trellis = trellis;  // must be set before begin() sizes the trellis
  CHECK(e->begin(rate, channels));
  CHECK(d->begin(rate, channels));
  const int fs = e->frameSize();
  static int16_t pcm[16384];
  CHECK(fs * channels <= (int)(sizeof(pcm) / sizeof(pcm[0])));
  double sig = 0, err = 0;
  for (int frame = 0; frame < 8; frame++) {
    for (int i = 0; i < fs * channels; i++) {
      pcm[i] = (int16_t)(12000 * sin((frame * fs + i / channels) * 0.03 *
                                     (1 + i % channels)));
    }
    AVPacket &packet = e->encode(pcm, fs * channels);
    AVFrame &out = d->decode(packet.data, packet.size);
    CHECK(out.nb_samples == fs);
    if (out.nb_samples != fs) continue;
    int16_t *o = (int16_t *)out.data[0];
    for (int i = 0; i < fs * channels; i++) {
      double a = pcm[i], b = o[i];
      sig += a * a;
      err += (a - b) * (a - b);
    }
  }
  double snr = 10 * log10(sig / (err + 1e-9));
  if (!(snr > min_snr)) {
    printf("quality: codec %d ch=%d snr=%.1f dB < %.1f dB\n", (int)id,
           channels, snr, min_snr);
  }
  CHECK(snr > min_snr);
  e->end();
  d->end();
  delete e;
  delete d;
}

// Minimum SNR per encoder/channel count, from measured round trips on a sine
// sweep. Floors are set a few dB below the measured values.
struct QualityCase {
  AVCodecID id;
  int rate;
  int channels;
  double min_snr;
};

static const QualityCase quality_cases[] = {
    {AV_CODEC_ID_ADPCM_IMA_WAV, 44100, 1, 40.0},
    {AV_CODEC_ID_ADPCM_IMA_WAV, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_IMA_SSI, 44100, 1, 38.0},
    {AV_CODEC_ID_ADPCM_IMA_SSI, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_IMA_ALP, 44100, 1, 36.0},
    {AV_CODEC_ID_ADPCM_IMA_ALP, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_MS, 44100, 1, 40.0},
    {AV_CODEC_ID_ADPCM_MS, 44100, 2, 40.0},
    {AV_CODEC_ID_ADPCM_SWF, 44100, 1, 40.0},
    {AV_CODEC_ID_ADPCM_SWF, 44100, 2, 40.0},
    {AV_CODEC_ID_ADPCM_YAMAHA, 44100, 1, 45.0},
    {AV_CODEC_ID_ADPCM_YAMAHA, 44100, 2, 40.0},
    {AV_CODEC_ID_ADPCM_IMA_APM, 22050, 1, 38.0},
    {AV_CODEC_ID_ADPCM_IMA_APM, 22050, 2, 30.0},
    {AV_CODEC_ID_ADPCM_IMA_AMV, 22050, 1, 35.0},
    {AV_CODEC_ID_ADPCM_ARGO, 44100, 1, 50.0},
    {AV_CODEC_ID_ADPCM_ARGO, 44100, 2, 45.0},
    {AV_CODEC_ID_ADPCM_IMA_WS, 44100, 1, 38.0},
    {AV_CODEC_ID_ADPCM_IMA_WS, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_PSX, 44100, 1, 30.0},
    {AV_CODEC_ID_ADPCM_PSX, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_IMA_DK4, 44100, 1, 30.0},
    {AV_CODEC_ID_ADPCM_IMA_DK4, 44100, 2, 30.0},
    {AV_CODEC_ID_ADPCM_AICA, 44100, 1, 40.0},
    {AV_CODEC_ID_ADPCM_AICA, 44100, 2, 40.0},
    {AV_CODEC_ID_ADPCM_IMA_OKI, 44100, 1, 40.0},
    {AV_CODEC_ID_ADPCM_IMA_OKI, 44100, 2, 40.0},
};

// Every decoder ID the decoder factory knows (IMA_QT is compiled out).
static const AVCodecID all_decoder_ids[] = {
    AV_CODEC_ID_ADPCM_4XM,
    AV_CODEC_ID_ADPCM_AFC,
    AV_CODEC_ID_ADPCM_AGM,
    AV_CODEC_ID_ADPCM_ARGO,
    AV_CODEC_ID_ADPCM_CT,
    AV_CODEC_ID_ADPCM_DTK,
    AV_CODEC_ID_ADPCM_EA,
    AV_CODEC_ID_ADPCM_EA_MAXIS_XA,
    AV_CODEC_ID_ADPCM_EA_R1,
    AV_CODEC_ID_ADPCM_EA_R2,
    AV_CODEC_ID_ADPCM_EA_R3,
    AV_CODEC_ID_ADPCM_EA_XAS,
    AV_CODEC_ID_ADPCM_IMA_ACORN,
    AV_CODEC_ID_ADPCM_IMA_ALP,
    AV_CODEC_ID_ADPCM_IMA_AMV,
    AV_CODEC_ID_ADPCM_IMA_APC,
    AV_CODEC_ID_ADPCM_IMA_APM,
    AV_CODEC_ID_ADPCM_IMA_CUNNING,
    AV_CODEC_ID_ADPCM_IMA_DAT4,
    AV_CODEC_ID_ADPCM_IMA_DK3,
    AV_CODEC_ID_ADPCM_IMA_EA_EACS,
    AV_CODEC_ID_ADPCM_IMA_EA_SEAD,
    AV_CODEC_ID_ADPCM_IMA_ISS,
    AV_CODEC_ID_ADPCM_IMA_MOFLEX,
    AV_CODEC_ID_ADPCM_IMA_MTF,
    AV_CODEC_ID_ADPCM_IMA_RAD,
    AV_CODEC_ID_ADPCM_IMA_SMJPEG,
    AV_CODEC_ID_ADPCM_IMA_SSI,
    AV_CODEC_ID_ADPCM_IMA_WAV,
    AV_CODEC_ID_ADPCM_IMA_WS,
    AV_CODEC_ID_ADPCM_MS,
    AV_CODEC_ID_ADPCM_MTAF,
    AV_CODEC_ID_ADPCM_SBPRO_2,
    AV_CODEC_ID_ADPCM_SBPRO_3,
    AV_CODEC_ID_ADPCM_SBPRO_4,
    AV_CODEC_ID_ADPCM_SWF,
    AV_CODEC_ID_ADPCM_THP,
    AV_CODEC_ID_ADPCM_THP_LE,
    AV_CODEC_ID_ADPCM_XA,
    AV_CODEC_ID_ADPCM_XMD,
    AV_CODEC_ID_ADPCM_YAMAHA,
    AV_CODEC_ID_ADPCM_ZORK,
};

// Decoder IDs that have no encoder: the encoder factory must return nullptr.
static const AVCodecID decode_only_ids[] = {
    AV_CODEC_ID_ADPCM_4XM,
    AV_CODEC_ID_ADPCM_AFC,
    AV_CODEC_ID_ADPCM_AGM,
    AV_CODEC_ID_ADPCM_CT,
    AV_CODEC_ID_ADPCM_DTK,
    AV_CODEC_ID_ADPCM_EA,
    AV_CODEC_ID_ADPCM_EA_MAXIS_XA,
    AV_CODEC_ID_ADPCM_EA_R1,
    AV_CODEC_ID_ADPCM_EA_R2,
    AV_CODEC_ID_ADPCM_EA_R3,
    AV_CODEC_ID_ADPCM_EA_XAS,
    AV_CODEC_ID_ADPCM_IMA_ACORN,
    AV_CODEC_ID_ADPCM_IMA_APC,
    AV_CODEC_ID_ADPCM_IMA_CUNNING,
    AV_CODEC_ID_ADPCM_IMA_DAT4,
    AV_CODEC_ID_ADPCM_IMA_DK3,
    AV_CODEC_ID_ADPCM_IMA_EA_EACS,
    AV_CODEC_ID_ADPCM_IMA_EA_SEAD,
    AV_CODEC_ID_ADPCM_IMA_ISS,
    AV_CODEC_ID_ADPCM_IMA_MOFLEX,
    AV_CODEC_ID_ADPCM_IMA_MTF,
    AV_CODEC_ID_ADPCM_IMA_RAD,
    AV_CODEC_ID_ADPCM_IMA_SMJPEG,
    AV_CODEC_ID_ADPCM_MTAF,
    AV_CODEC_ID_ADPCM_SBPRO_2,
    AV_CODEC_ID_ADPCM_SBPRO_3,
    AV_CODEC_ID_ADPCM_SBPRO_4,
    AV_CODEC_ID_ADPCM_THP,
    AV_CODEC_ID_ADPCM_THP_LE,
    AV_CODEC_ID_ADPCM_XA,
    AV_CODEC_ID_ADPCM_XMD,
    AV_CODEC_ID_ADPCM_ZORK,
};

// Encoders that support trellis quantization (avctx.trellis > 0).
struct TrellisCase {
  AVCodecID id;
  int channels;
  double min_snr;
};

static const TrellisCase trellis_cases[] = {
    {AV_CODEC_ID_ADPCM_IMA_WAV, 1, 38.0}, {AV_CODEC_ID_ADPCM_IMA_WAV, 2, 30.0},
    {AV_CODEC_ID_ADPCM_MS, 1, 45.0},      {AV_CODEC_ID_ADPCM_MS, 2, 38.0},
    {AV_CODEC_ID_ADPCM_SWF, 1, 40.0},     {AV_CODEC_ID_ADPCM_SWF, 2, 40.0},
    {AV_CODEC_ID_ADPCM_YAMAHA, 1, 45.0},  {AV_CODEC_ID_ADPCM_YAMAHA, 2, 40.0},
};

// Trellis must round-trip too; run each level the encoder accepts.
static void testTrellis() {
  for (const TrellisCase &c : trellis_cases) {
    for (int level : {1, 3}) {
      testQuality(c.id, 44100, c.channels, c.min_snr, level);
    }
  }
}

// Re-begin an encoder with a different channel count and check that each
// configuration still produces packets of the advertised size.
static void testEncoderRebegin() {
  ADPCMEncoder *e = ADPCMEncoderFactory::create(AV_CODEC_ID_ADPCM_IMA_DK4);
  CHECK(e != nullptr);
  if (!e) return;
  static int16_t pcm[4096];
  for (int ch : {1, 2, 1}) {
    CHECK(e->begin(44100, ch));
    const int samples = e->frameSize() * ch;
    for (int i = 0; i < samples; i++) pcm[i] = (int16_t)(i * 31);
    AVPacket &packet = e->encode(pcm, samples);
    CHECK(packet.size == e->blockAlign());
    e->end();
  }
  delete e;
}

// Every encoder must emit exactly blockAlign() bytes per frame.
static void testEncoderPacketSizes() {
  static const AVCodecID ids[] = {
      AV_CODEC_ID_ADPCM_IMA_WAV, AV_CODEC_ID_ADPCM_IMA_SSI,
      AV_CODEC_ID_ADPCM_IMA_ALP, AV_CODEC_ID_ADPCM_MS,
      AV_CODEC_ID_ADPCM_SWF,     AV_CODEC_ID_ADPCM_YAMAHA,
      AV_CODEC_ID_ADPCM_IMA_APM, AV_CODEC_ID_ADPCM_ARGO,
      AV_CODEC_ID_ADPCM_IMA_WS,  AV_CODEC_ID_ADPCM_PSX,
      AV_CODEC_ID_ADPCM_IMA_DK4, AV_CODEC_ID_ADPCM_AICA,
      AV_CODEC_ID_ADPCM_IMA_OKI,
  };
  static int16_t pcm[16384];
  for (AVCodecID id : ids) {
    ADPCMEncoder *e = ADPCMEncoderFactory::create(id);
    CHECK(e != nullptr);
    if (!e) continue;
    CHECK(e->begin(44100, 1));
    const int samples = e->frameSize();
    for (int i = 0; i < samples; i++) pcm[i] = (int16_t)((i * 53) % 9000);
    AVPacket &packet = e->encode(pcm, samples);
    CHECK(packet.size == e->blockAlign());
    e->end();
    delete e;
  }
}

// Decode-only formats must not hand out an encoder.
static void testDecodeOnlyHasNoEncoder() {
  for (AVCodecID id : decode_only_ids) {
    ADPCMEncoder *e = ADPCMEncoderFactory::create(id);
    CHECK(e == nullptr);
    delete e;
  }
}

// Feed every decoder random and degenerate packets. The decoder may reject
// them, but it must never write past its buffers (run under ASan/UBSan) and
// it must never return more samples than the frame size.
static void testDecoderFuzz() {
  uint32_t seed = 12345;
  auto next = [&seed]() {
    seed = seed * 1664525u + 1013904223u;
    return seed >> 8;
  };
  static uint8_t buf[2048];
  for (AVCodecID id : all_decoder_ids) {
    for (int channels : {1, 2}) {
      ADPCMDecoder *d = ADPCMDecoderFactory::create(id);
      if (d == nullptr) break;
      if (!d->begin(44100, channels)) {
        delete d;
        continue;
      }
      const int limit = d->frameSize();
      // zero-size packet
      AVFrame &empty = d->decode(buf, 0);
      CHECK(empty.nb_samples == 0);
      for (int round = 0; round < 40; round++) {
        size_t size = next() % sizeof(buf);
        for (size_t i = 0; i < size; i++) buf[i] = (uint8_t)next();
        AVFrame &out = d->decode(buf, size);
        CHECK(out.nb_samples <= limit);
      }
      d->end();
      delete d;
    }
  }
}

// Vector operations beyond the basics covered by testVectorSemantics().
static void testVectorMore() {
  ADPCMVector<int> v;
  for (int i = 0; i < 5; i++) v.push_back(i);  // 0 1 2 3 4
  v.push_front(-1);                             // -1 0 1 2 3 4
  CHECK(v.size() == 6);
  CHECK(v[0] == -1);
  CHECK(v.indexOf(3) == 4);
  CHECK(v.contains(4));
  CHECK(!v.contains(99));

  v.erase(0);  // 0 1 2 3 4
  CHECK(v.size() == 5);
  CHECK(v[0] == 0 && v[4] == 4);

  v.pop_back();  // 0 1 2 3
  v.pop_front(); // 1 2 3
  CHECK(v.size() == 3);
  CHECK(v[0] == 1 && v[2] == 3);

  ADPCMVector<int> filled;
  filled.resize(4, 7);
  CHECK(filled.size() == 4);
  for (int j = 0; j < 4; j++) CHECK(filled[j] == 7);

  filled.shrink_to_fit();
  CHECK(filled.capacity() == 4);
  CHECK(filled.size() == 4 && filled[3] == 7);

  ADPCMVector<int> other;
  other.push_back(42);
  v.swap(other);
  CHECK(v.size() == 1 && v[0] == 42);
  CHECK(other.size() == 3);

  // range iteration visits every element
  int sum = 0;
  for (int x : other) sum += x;
  CHECK(sum == 1 + 2 + 3);

  v.clear();
  CHECK(v.empty());
  v.reset();
  CHECK(!v);
}

int main() {
  testDecoderBeginWithoutEncoder();
  testDecoderRebegin();
  for (const CodecCase &c : roundtrip_codecs) {
    testRoundTrip(c, 1);
    if (c.maxChannels >= 2) testRoundTrip(c, 2);
  }
  // Issue 5: more channels than the encoder supports must be rejected
  ADPCMEncoder *e = ADPCMEncoderFactory::create(AV_CODEC_ID_ADPCM_IMA_WAV);
  CHECK(e != nullptr);
  if (e) {
    CHECK(e->begin(44100, ADPCM_MAX_CHANNELS + 1) == false);
    delete e;
  }
  testVectorSemantics();
  testSwfRoundTrip(1);
  testSwfRoundTrip(2);
  for (const QualityCase &q : quality_cases) {
    testQuality(q.id, q.rate, q.channels, q.min_snr);
  }
  testTrellis();
  testEncoderRebegin();
  testEncoderPacketSizes();
  testDecodeOnlyHasNoEncoder();
  testDecoderFuzz();
  testVectorMore();

  if (failures == 0) {
    printf("all regression checks passed\n");
    return 0;
  }
  printf("%d check(s) failed\n", failures);
  return 1;
}
