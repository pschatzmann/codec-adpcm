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

  if (failures == 0) {
    printf("all regression checks passed\n");
    return 0;
  }
  printf("%d check(s) failed\n", failures);
  return 1;
}
