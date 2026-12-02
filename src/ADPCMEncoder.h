#pragma once
#include "ADPCM.h"
#include "ADPCMCodec.h"
#include "adpcm/BitWriter.h"
#include "adpcm/ByteWriter.h"


namespace adpcm_ffmpeg {

/**
 * @brief ADPCM Encoder
 * @author Phil Schatzmann
 * @copyright GPLv3
 */
/**
 * Writes 4 bit values most significant nibble first, which is the byte layout
 * the decoders read. BitWriter writes little-endian bits by default, so these
 * formats use this writer instead.
 */
struct NibbleWriter {
  uint8_t *out;
  int pos = 0;
  void put(int nibble) {
    if (pos & 1) {
      out[pos >> 1] |= nibble & 0x0F;
    } else {
      out[pos >> 1] = (uint8_t)((nibble & 0x0F) << 4);
    }
    pos++;
  }
};

class ADPCMEncoder : public ADPCMCodec {
 public:
  ADPCMEncoder() : ADPCMCodec() {
    setBlockSize(ADAPCM_DEFAULT_BLOCK_SIZE);
    avctx.priv_data = (uint8_t *)&enc_ctx;
  }

  // release encoder buffers even if end() was not called explicitly
  ~ADPCMEncoder() override { adpcm_encode_close(); }

  bool begin(int sampleRate, int channels) {
    // extended_data holds one pointer per channel
    if (channels <= 0 || channels > ADPCM_MAX_CHANNELS) return false;
    avctx.sample_rate = sampleRate;
    avctx.nb_channels = channels;
    avctx.sample_fmt = sample_formats[0];
    bool rc = adpcm_encode_init() == 0;
    return rc;
  }

  void end() { adpcm_encode_close(); }

  AVPacket &encode(int16_t *data, size_t sampleCount) {
    frame.nb_samples = sampleCount / avctx.nb_channels;
    // fill data
    frame.data[0] = (uint8_t *)data;

    // fill extended_data
    frame.extended_data = extended_data;
    if (channels() == 1 || !isPlanar()) {
      extended_data[0] = data;
    } else {
      // planar codec with multiple channels: split the interleaved samples
      // into one separate array per channel
      frame_extended_data_vectors.resize(channels());
      for (int ch=0;ch<channels();ch++){
        frame_extended_data_vectors[ch].resize(sampleCount/channels());
        extended_data[ch] = &frame_extended_data_vectors[ch][0];
      }

      // fill with data
      for (int j = 0; j < sampleCount / channels(); j++) {
        for (int ch=0;ch<channels();ch++){
          frame_extended_data_vectors[ch][j] = data[(j * channels()) + ch];
        }
      }
    }

    int got_packet_ptr = 0;
    int buf_size = sampleCount > (size_t)avctx.block_align ? sampleCount : avctx.block_align;
    av_packet_data.resize(buf_size);
    result.data = &av_packet_data[0];

    int rc = adpcm_encode_frame(&result, &frame, &got_packet_ptr);
    if (rc != 0 || !got_packet_ptr) {
      result.size = 0;
    }
    return result;
  }


  virtual bool is_trellis() { return false; }

  int blockAlign() { return avctx.block_align;}

 protected:

  /**
   * Quantizes one subframe of n samples for the GameCube style DSP ADPCM
   * family (AFC, THP). Each coefficient pair (coef1[i], coef2[i]) and scale
   * exponent is tried, the one with the lowest error wins, and the history of
   * cs is advanced to the values the decoder will reconstruct. Nibbles are
   * written high nibble first, two per byte.
   */
  void encodeDSPSubframe(ADPCMChannelStatus *cs, const int16_t *in, int n,
                         const int16_t *coef1, const int16_t *coef2,
                         int npairs, uint8_t *nibbles_out, int &best_index,
                         int &best_exp) {
    long long best_err = -1;
    int best_nib[32] = {0};
    int best_s1 = 0, best_s2 = 0;
    best_index = 0;
    best_exp = 0;

    for (int index = 0; index < npairs; index++) {
      const int f1 = coef1[index];
      const int f2 = coef2[index];
      for (int exp = 0; exp < 16; exp++) {
        const int scale = 1 << exp;
        int nib[32];
        int s1 = cs->sample1, s2 = cs->sample2;
        long long err = 0;
        for (int i = 0; i < n; i++) {
          // same prediction and reconstruction as the DSP decoders
          const int pred = (s1 * f1 + s2 * f2) >> 11;
          const int diff = in[i] - pred;
          const int base = diff >= 0 ? (diff + scale / 2) / scale
                                     : -((-diff + scale / 2) / scale);
          int best_n = 0, best_e = 0x7fffffff, best_c = 0;
          for (int cand = base - 1; cand <= base + 1; cand++) {
            const int v = cand < -8 ? -8 : (cand > 7 ? 7 : cand);
            const int clipped = av_clip_int16(pred + v * scale);
            int e = in[i] - clipped;
            if (e < 0) e = -e;
            if (e < best_e) {
              best_e = e;
              best_n = v;
              best_c = clipped;
            }
          }
          nib[i] = best_n;
          err += (long long)best_e * best_e;
          s2 = s1;
          s1 = best_c;
        }
        if (best_err < 0 || err < best_err) {
          best_err = err;
          best_index = index;
          best_exp = exp;
          best_s1 = s1;
          best_s2 = s2;
          memcpy(best_nib, nib, sizeof(int) * n);
        }
      }
    }

    for (int k = 0; k < (n + 1) / 2; k++) {
      const int hi = best_nib[2 * k] & 0x0F;
      const int lo = (2 * k + 1 < n) ? (best_nib[2 * k + 1] & 0x0F) : 0;
      nibbles_out[k] = (uint8_t)((hi << 4) | lo);
    }
    cs->sample1 = best_s1;
    cs->sample2 = best_s2;
  }
  AVPacket result;
  AVFrame frame;
  int16_t *extended_data[ADPCM_MAX_CHANNELS] = {0};
  ADPCMVector<uint8_t> av_packet_data;
  ADPCMVector<ADPCMVector<int16_t>> frame_extended_data_vectors;
  // encoding data
  int st, pkt_size, ret;
  const int16_t *samples;
  const int16_t *const *samples_p;
  uint8_t *dst;
  ADPCMEncodeContext *c;
  ADPCMEncodeContext *s;

  virtual int adpcm_encode_init_impl() = 0;

  /// size of the packet produced for frame; codecs whose packets differ in
  /// size (e.g. a first packet with extra data) override this
  virtual int packetSize(const AVFrame *frame) {
    if (avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_SSI ||
        avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_ALP ||
        avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_APM ||
        avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_WS)
      return (frame->nb_samples * channels() + 1) / 2;
    return avctx.block_align;
  }

  virtual int adpcm_encode_init() {
    s = (ADPCMEncodeContext *)avctx.priv_data;

    if (s == NULL) {
      return -1;
    }

    /*
     * AMV's block size has to match that of the corresponding video
     * stream. Relax the POT requirement.
     */
    if (avctx.codec_id != AV_CODEC_ID_ADPCM_IMA_AMV &&
        (s->block_size & (s->block_size - 1))) {
      av_log(avctx, AV_LOG_ERROR, "block size must be power of 2: %d\n",
             s->block_size);
      return AVERROR(AVERROR_INVALID);
    }

    if (avctx.trellis) {
      int frontier, max_paths;

      if ((unsigned)avctx.trellis > 16U) {
        av_log(avctx, AV_LOG_ERROR, "invalid trellis size\n");
        return AVERROR(AVERROR_INVALID);
      }

      if (avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_SSI ||
          avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_APM ||
          avctx.codec_id == AV_CODEC_ID_ADPCM_ARGO ||
          avctx.codec_id == AV_CODEC_ID_ADPCM_IMA_WS) {
        /*
         * The current trellis implementation doesn't work for extended
         * runs of samples without periodic resets. Disallow it.
         */
        av_log(avctx, AV_LOG_ERROR, "trellis not supported\n");
        return AVERROR_PATCHWELCOME;
      }

      frontier = 1 << avctx.trellis;
      max_paths = frontier * FREEZE_INTERVAL;
      freeArray(s->paths);
      freeArray(s->node_buf);
      freeArray(s->nodep_buf);
      freeArray(s->trellis_hash);
      if (!allocArray(s->paths, max_paths) ||
          !allocArray(s->node_buf, 2 * frontier) ||
          !allocArray(s->nodep_buf, 2 * frontier) ||
          !allocArray(s->trellis_hash, 65536))
        return AVERROR(AVERROR_MEMORY);
    }

    avctx.bits_per_coded_sample = av_get_bits_per_sample();

    return adpcm_encode_init_impl();
  }

  int adpcm_encode_close() {
    ADPCMEncodeContext *s = (ADPCMEncodeContext *)avctx.priv_data;
    freeArray(s->paths);
    freeArray(s->node_buf);
    freeArray(s->nodep_buf);
    freeArray(s->trellis_hash);
    // extradata is allocated by some encoders' init (e.g. MS, APM)
    freeArray(avctx.extradata);
    avctx.extradata_size = 0;

    return 0;
  }

  inline uint8_t adpcm_ima_compress_sample(ADPCMChannelStatus *c,
                                           int16_t sample) {
    int delta = sample - c->prev_sample;
    int nibble = FFMIN(7, abs(delta) * 4 / ff_adpcm_step_table[c->step_index]) +
                 (delta < 0) * 8;
    c->prev_sample += ((ff_adpcm_step_table[c->step_index] *
                        ff_adpcm_yamaha_difflookup[nibble]) /
                       8);
    c->prev_sample = av_clip_int16(c->prev_sample);
    c->step_index =
        av_clip(c->step_index + ff_adpcm_index_table[nibble], 0, 88);
    return nibble;
  }

  /// Picks the IMA nibble closest to target and advances the state exactly as
  /// the decoder's adpcm_ima_expand_nibble(cs, nibble, shift) does.
  inline uint8_t adpcm_ima_quantize(ADPCMChannelStatus *cs, int target,
                                    int shift) {
    int step = ff_adpcm_step_table[cs->step_index];
    int diff = target - cs->predictor;
    int mag = diff < 0 ? -diff : diff;

    int best = 0, best_e = 0x7fffffff;
    for (int d = 0; d < 8; d++) {
      int rec = ((2 * d + 1) * step) >> shift;
      int e = mag > rec ? mag - rec : rec - mag;
      if (e < best_e) {
        best_e = e;
        best = d;
      }
    }
    int nibble = best | (diff < 0 ? 8 : 0);

    int rec = ((2 * best + 1) * step) >> shift;
    cs->predictor = av_clip_int16(cs->predictor + (nibble & 8 ? -rec : rec));
    cs->step_index =
        av_clip(cs->step_index + ff_adpcm_index_table[nibble], 0, 88);
    return (uint8_t)nibble;
  }

  inline uint8_t adpcm_ima_qt_compress_sample(ADPCMChannelStatus *c,
                                              int16_t sample) {
    int delta = sample - c->prev_sample;
    int diff, step = ff_adpcm_step_table[c->step_index];
    int nibble = 8 * (delta < 0);

    delta = abs(delta);
    diff = delta + (step >> 3);

    if (delta >= step) {
      nibble |= 4;
      delta -= step;
    }
    step >>= 1;
    if (delta >= step) {
      nibble |= 2;
      delta -= step;
    }
    step >>= 1;
    if (delta >= step) {
      nibble |= 1;
      delta -= step;
    }
    diff -= delta;

    if (nibble & 8)
      c->prev_sample -= diff;
    else
      c->prev_sample += diff;

    c->prev_sample = av_clip_int16(c->prev_sample);
    c->step_index =
        av_clip(c->step_index + ff_adpcm_index_table[nibble], 0, 88);

    return nibble;
  }

  inline uint8_t adpcm_yamaha_compress_sample(ADPCMChannelStatus *c,
                                              int16_t sample) {
    int nibble, delta;

    if (!c->step) {
      c->predictor = 0;
      c->step = 127;
    }

    delta = sample - c->predictor;

    nibble = FFMIN(7, abs(delta) * 4 / c->step) + (delta < 0) * 8;

    c->predictor += ((c->step * ff_adpcm_yamaha_difflookup[nibble]) / 8);
    c->predictor = av_clip_int16(c->predictor);
    c->step = (c->step * ff_adpcm_yamaha_indexscale[nibble]) >> 8;
    c->step = av_clip(c->step, 127, 24576);

    return nibble;
  }

  virtual int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                                      int *got_packet_ptr) = 0;

  virtual int adpcm_encode_frame(AVPacket *avpkt, const AVFrame *frame,
                                 int *got_packet_ptr) {
    c = (ADPCMEncodeContext *)avctx.priv_data;

    samples = (const int16_t *)frame->data[0];
    samples_p = (const int16_t *const *)frame->extended_data;
    assert(samples_p != NULL);
    assert(samples != NULL);
    st = channels() == 2;

    pkt_size = packetSize(frame);
    if ((ret = ff_get_encode_buffer(&avctx, avpkt, pkt_size, 0)) < 0)
      return ret;
    dst = avpkt->data;

    int rc = adpcm_encode_frame_impl(avpkt, frame, got_packet_ptr);
    if (rc != AV_OK) return rc;

    *got_packet_ptr = 1;
    return 0;
  }
};

class ADPCMEncoderTrellis : public ADPCMEncoder {
 public:
  bool is_trellis() { return avctx.trellis; }
  void set_trellis(bool flag) { avctx.trellis = flag;}
  void store_node(int STEP_INDEX, int cur_nibble) {
    int d;
    uint32_t ssd;
    int pos;
    TrellisNode *u;
    uint8_t *h;
    dec_sample = av_clip_int16(dec_sample);
    d = sample - dec_sample;
    ssd = nodes[j]->ssd +
          d * (unsigned)d; /* Check for wraparound, skip such samples
                            * completely.          \
                            * Note, changing ssd to a 64 bit variable would be \
                            * simpler, avoiding this check, but it's slower on \
                            * x86 32 bit at the moment. */
    if (ssd < nodes[j]->ssd) {
      return;
    }
    h = &hash[(uint16_t)dec_sample];
    if (*h == generation) return;
    if (heap_pos < frontier) {
      pos = heap_pos++;
    } else { /* Try to replace one of the leaf nodes with the new          \
              * one, but try a different slot each time. */
      pos = (frontier >> 1) + (heap_pos & ((frontier >> 1) - 1));
      if (ssd > nodes_next[pos]->ssd) return;
      heap_pos++;
    }
    *h = generation;
    u = nodes_next[pos];
    if (!u) {
      av_assert(pathn < FREEZE_INTERVAL << avctx.trellis);
      u = t++;
      nodes_next[pos] = u;
      u->path = pathn++;
    }
    u->ssd = ssd;
    u->step = STEP_INDEX;
    u->sample2 = nodes[j]->sample1;
    u->sample1 = dec_sample;
    paths[u->path].nibble = cur_nibble;
    paths[u->path].prev =
        nodes[j]->path; /* Sift the newly inserted node up in the heap to \
                         * restore the heap property. */
    while (pos > 0) {
      int parent = (pos - 1) >> 1;
      if (nodes_next[parent]->ssd <= ssd) break;
      FFSWAP(TrellisNode *, nodes_next[parent], nodes_next[pos]);
      pos = parent;
    }
  }

  void loop_nodes(int16_t STEP_TABLE, int step) {
    const int predictor = nodes[j]->sample1;
    const int div = (sample - predictor) * 4 / STEP_TABLE;
    int nmin = av_clip(div - range, -7, 6);
    int nmax = av_clip(div + range, -6, 7);
    if (nmin <= 0) nmin--; /* distinguish -0 from +0 */
    if (nmax < 0) nmax--;
    for (nidx = nmin; nidx <= nmax; nidx++) {
      nibble = nidx < 0 ? 7 - nidx : nidx;
      dec_sample =
          predictor + (STEP_TABLE * ff_adpcm_yamaha_difflookup[nibble]) / 8;
      if (version == AV_CODEC_ID_ADPCM_IMA_WAV ||
          version == AV_CODEC_ID_ADPCM_IMA_QT ||
          version == AV_CODEC_ID_ADPCM_IMA_AMV ||
          version == AV_CODEC_ID_ADPCM_SWF) {
        store_node(av_clip(step + ff_adpcm_index_table[nibble], 0, 88), nibble);
      } else {
        store_node(av_clip((step * ff_adpcm_yamaha_indexscale[nibble]) >> 8,
                           127, 24576), nibble);
      }
    }
  }

  void adpcm_compress_trellis(const int16_t *samples, uint8_t *dst,
                              ADPCMChannelStatus *c, int n, int stride) {
    // FIXME 6% faster if frontier is a compile-time constant
    s = (ADPCMEncodeContext *)avctx.priv_data;
    frontier = 1 << avctx.trellis;
    version = avctx.codec_id;
    paths = s->paths;
    node_buf = s->node_buf;
    nodep_buf = s->nodep_buf;
    nodes = nodep_buf;  // nodes[] is always sorted by .ssd
    nodes_next = nodep_buf + frontier;
    pathn = 0;
    froze = -1;
    generation = 0;
    hash = s->trellis_hash;
    memset(hash, 0xff, 65536 * sizeof(*hash));

    memset(nodep_buf, 0, 2 * frontier * sizeof(*nodep_buf));
    nodes[0] = node_buf + frontier;
    nodes[0]->ssd = 0;
    nodes[0]->path = 0;
    nodes[0]->step = c->step_index;
    nodes[0]->sample1 = c->sample1;
    nodes[0]->sample2 = c->sample2;
    if (version == AV_CODEC_ID_ADPCM_IMA_WAV ||
        version == AV_CODEC_ID_ADPCM_IMA_QT ||
        version == AV_CODEC_ID_ADPCM_IMA_AMV ||
        version == AV_CODEC_ID_ADPCM_SWF)
      nodes[0]->sample1 = c->prev_sample;
    if (version == AV_CODEC_ID_ADPCM_MS) nodes[0]->step = c->idelta;
    if (version == AV_CODEC_ID_ADPCM_YAMAHA) {
      if (c->step == 0) {
        nodes[0]->step = 127;
        nodes[0]->sample1 = 0;
      } else {
        nodes[0]->step = c->step;
        nodes[0]->sample1 = c->predictor;
      }
    }

    for (i = 0; i < n; i++) {
      t = node_buf + frontier * (i & 1);
      sample = samples[i * stride];
      heap_pos = 0;
      memset(nodes_next, 0, frontier * sizeof(TrellisNode *));
      for (j = 0; j < frontier && nodes[j]; j++) {
        // higher j have higher ssd already, so they're likely
        // to yield a suboptimal next sample too
        range = (j < frontier / 2) ? 1 : 0;
        const int step = nodes[j]->step;
        if (version == AV_CODEC_ID_ADPCM_MS) {
          const int predictor = ((nodes[j]->sample1 * c->coeff1) +
                                 (nodes[j]->sample2 * c->coeff2)) /
                                64;
          const int div = (sample - predictor) / step;
          const int nmin = av_clip(div - range, -8, 6);
          const int nmax = av_clip(div + range, -7, 7);
          for (nidx = nmin; nidx <= nmax; nidx++) {
            nibble = nidx & 0xf;
            dec_sample = predictor + nidx * step;
            store_node(
                FFMAX(16, (ff_adpcm_AdaptationTable[nibble] * step) >> 8), nibble);
          }
        } else if (version == AV_CODEC_ID_ADPCM_IMA_WAV ||
                   version == AV_CODEC_ID_ADPCM_IMA_QT ||
                   version == AV_CODEC_ID_ADPCM_IMA_AMV ||
                   version == AV_CODEC_ID_ADPCM_SWF) {
          loop_nodes(ff_adpcm_step_table[step], step);
        } else {  // AV_CODEC_ID_ADPCM_YAMAHA
          loop_nodes(step, step);
        }
      }

      u = nodes;
      nodes = nodes_next;
      nodes_next = u;

      generation++;
      if (generation == 255) {
        memset(hash, 0xff, 65536 * sizeof(*hash));
        generation = 0;
      }

      // prevent overflow
      if (nodes[0]->ssd > (1 << 28)) {
        for (j = 1; j < frontier && nodes[j]; j++)
          nodes[j]->ssd -= nodes[0]->ssd;
        nodes[0]->ssd = 0;
      }

      // merge old paths to save memory
      if (i == froze + FREEZE_INTERVAL) {
        p = &paths[nodes[0]->path];
        for (k = i; k > froze; k--) {
          dst[k] = p->nibble;
          p = &paths[p->prev];
        }
        froze = i;
        pathn = 0;
        // other nodes might use paths that don't coincide with the frozen one.
        // checking which nodes do so is too slow, so just kill them all.
        // this also slightly improves quality, but I don't know why.
        memset(nodes + 1, 0, (frontier - 1) * sizeof(TrellisNode *));
      }
    }

    p = &paths[nodes[0]->path];
    for (i = n - 1; i > froze; i--) {
      dst[i] = p->nibble;
      p = &paths[p->prev];
    }

    c->predictor = nodes[0]->sample1;
    c->sample1 = nodes[0]->sample1;
    c->sample2 = nodes[0]->sample2;
    c->step_index = nodes[0]->step;
    c->step = nodes[0]->step;
    c->idelta = nodes[0]->step;
  }

 protected:
  int frontier;
  int version;
  TrellisPath *paths, *p;
  TrellisNode *node_buf;
  TrellisNode **nodep_buf;
  TrellisNode **nodes;  // nodes[] is always sorted by .ssd
  TrellisNode **nodes_next;
  TrellisNode **u;
  TrellisNode *t;

  int pathn = 0, froze = -1, i, j, k, generation = 0;
  uint8_t *hash;
  int dec_sample = 0;
  int sample = 0;
  int nibble = 0;
  int nidx = 0;
  int range = 0;
  int heap_pos = 0;
};

class EncoderADPCM_IMA_WAV : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_IMA_WAV() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_WAV);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }
 protected:
  int adpcm_encode_init_impl() {
    /* each 16 bits sample gives one nibble
       and we have 4 bytes per channel overhead */
    avctx.frame_size = (s->block_size - 4 * channels()) * 8 / (4 * channels()) + 1;
    /* seems frame_size isn't taken into account...
       have to buffer the samples :-( */
    avctx.block_align = s->block_size;
    avctx.bits_per_coded_sample = 4;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    int blocks = (frame->nb_samples - 1) / 8;

    for (int ch = 0; ch < channels(); ch++) {
      ADPCMChannelStatus *status = &c->status[ch];
      status->prev_sample = samples_p[ch][0];
      /* status->step_index = 0;
         XXX: not sure how to init the state machine */
      ByteWriter(dst).putLe16(status->prev_sample);
      *dst++ = status->step_index;
      *dst++ = 0; /* unknown */
    }

    /* stereo: 4 bytes (8 samples) for left, 4 bytes for right */
    if (avctx.trellis > 0) {
      uint8_t *buf;
      if (!allocArray(buf, channels() * blocks * 8))
        return AVERROR(AVERROR_MEMORY);
      for (int ch = 0; ch < channels(); ch++) {
        adpcm_compress_trellis(&samples_p[ch][1], buf + ch * blocks * 8,
                               &c->status[ch], blocks * 8, 1);
      }
      for (int i = 0; i < blocks; i++) {
        for (int ch = 0; ch < channels(); ch++) {
          uint8_t *buf1 = buf + ch * blocks * 8 + i * 8;
          for (int j = 0; j < 8; j += 2) *dst++ = buf1[j] | (buf1[j + 1] << 4);
        }
      }
      delete[] buf;
    } else {
      for (int i = 0; i < blocks; i++) {
        for (int ch = 0; ch < channels(); ch++) {
          ADPCMChannelStatus *status = &c->status[ch];
          const int16_t *smp = &samples_p[ch][1 + i * 8];
          for (int j = 0; j < 8; j += 2) {
            uint8_t v = adpcm_ima_compress_sample(status, smp[j]);
            v |= adpcm_ima_compress_sample(status, smp[j + 1]) << 4;
            *dst++ = v;
          }
        }
      }
    }
    return AV_OK;
  }
};

/**
 * @brief QuickTime IMA ADPCM encoder (mono or stereo). Each channel is a 34 byte
 * block: a big-endian 16-bit header (9 bit predictor in the high bits, 7 bit
 * step index in the low bits), then 64 samples as 4-bit nibbles, the first
 * sample in the low nibble. Mirrors DecoderADPCM_IMA_QT. The bytes are written
 * directly because the bit writer orders the bits of a 4-bit pair the other way.
 */
class EncoderADPCM_IMA_QT : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_IMA_QT() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_QT);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }


 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = 64;
    avctx.block_align = 34 * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    uint8_t *out = dst;
    for (int ch = 0; ch < channels(); ch++) {
      ADPCMChannelStatus *status = &c->status[ch];
      // the decoder keeps its own predictor when the step index matches and
      // the header predictor is within 127, so the header only needs the
      // predictor at the start of the block (its low 7 bits are dropped)
      uint16_t hdr = (uint16_t)((status->prev_sample & ~0x7F) |
                                (status->step_index & 0x7F));
      *out++ = (uint8_t)(hdr >> 8);
      *out++ = (uint8_t)(hdr & 0xFF);

      if (avctx.trellis > 0) {
        uint8_t nibbles[64];
        adpcm_compress_trellis(&samples_p[ch][0], nibbles, status, 64, 1);
        for (int i = 0; i < 64; i += 2)
          *out++ = (uint8_t)((nibbles[i] & 0x0F) | ((nibbles[i + 1] & 0x0F) << 4));
        status->prev_sample = status->predictor;
      } else {
        for (int i = 0; i < 64; i += 2) {
          int t1 = adpcm_ima_qt_compress_sample(status, samples_p[ch][i]);
          int t2 = adpcm_ima_qt_compress_sample(status, samples_p[ch][i + 1]);
          *out++ = (uint8_t)((t1 & 0x0F) | ((t2 & 0x0F) << 4));
        }
      }
    }
    assert(out - dst == pkt_size);
    return AV_OK;
  }
};

class EncoderADPCM_IMA_SSI : public ADPCMEncoder {
 public:
  EncoderADPCM_IMA_SSI() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_SSI);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = s->block_size * 2 / channels();
    avctx.block_align = s->block_size;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    NibbleWriter pb{dst};

    av_assert(avctx.trellis == 0);

    for (int i = 0; i < frame->nb_samples; i++) {
      for (int ch = 0; ch < channels(); ch++) {
        pb.put(
                 adpcm_ima_qt_compress_sample(c->status + ch, *samples++));
      }
    }

    return AV_OK;
  }
};

class EncoderADPCM_IMA_ALP : public ADPCMEncoder {
 public:
  EncoderADPCM_IMA_ALP() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_ALP);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

  inline uint8_t adpcm_ima_alp_compress_sample(ADPCMChannelStatus *c,
                                               int16_t sample) {
    const int delta = sample - c->prev_sample;
    const int step = ff_adpcm_step_table[c->step_index];
    const int sign = (delta < 0) * 8;

    int nibble = FFMIN(abs(delta) * 4 / step, 7);
    int diff = (step * nibble) >> 2;
    if (sign) diff = -diff;

    nibble = sign | nibble;

    c->prev_sample += diff;
    c->prev_sample = av_clip_int16(c->prev_sample);
    c->step_index =
        av_clip(c->step_index + ff_adpcm_index_table[nibble], 0, 88);
    return nibble;
  }

 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = s->block_size * 2 / channels();
    avctx.block_align = s->block_size;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    NibbleWriter pb{dst};

    av_assert(avctx.trellis == 0);

    for (int n = frame->nb_samples / 2; n > 0; n--) {
      for (int ch = 0; ch < channels(); ch++) {
        pb.put(
                 adpcm_ima_alp_compress_sample(c->status + ch, *samples++));
        pb.put(
                 adpcm_ima_alp_compress_sample(c->status + ch, samples[st]));
      }
      samples += channels();
    }

    return AV_OK;
  }
};

class EncoderADPCM_MS : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_MS() {
    setCodecID(AV_CODEC_ID_ADPCM_MS);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

  inline uint8_t adpcm_ms_compress_sample(ADPCMChannelStatus *c,
                                          int16_t sample) {
    int predictor, nibble, bias;

    predictor =
        (((c->sample1) * (c->coeff1)) + ((c->sample2) * (c->coeff2))) / 64;

    nibble = sample - predictor;
    if (nibble >= 0)
      bias = c->idelta / 2;
    else
      bias = -c->idelta / 2;

    nibble = (nibble + bias) / c->idelta;
    nibble = av_clip_intp2(nibble, 3) & 0x0F;

    predictor += ((nibble & 0x08) ? (nibble - 0x10) : nibble) * c->idelta;

    c->sample2 = c->sample1;
    c->sample1 = av_clip_int16(predictor);

    c->idelta = (ff_adpcm_AdaptationTable[nibble] * c->idelta) >> 8;
    if (c->idelta < 16) c->idelta = 16;

    return nibble;
  }

 protected:
  int adpcm_encode_init_impl() {
    uint8_t *extradata;
    /* each 16 bits sample gives one nibble
       and we have 7 bytes per channel overhead */
    avctx.frame_size = (s->block_size - 7 * channels()) * 2 / channels() + 2;
    avctx.bits_per_coded_sample = 4;
    avctx.block_align = s->block_size;
    if (!(avctx.extradata =
              new uint8_t[32 + AV_INPUT_BUFFER_PADDING_SIZE]))
      return AVERROR(AVERROR_MEMORY);
    avctx.extradata_size = 32;
    extradata = avctx.extradata;
    ByteWriter(extradata).putLe16(avctx.frame_size);
    ByteWriter(extradata).putLe16(7); /* wNumCoef */
    for (int i = 0; i < 7; i++) {
      ByteWriter(extradata).putLe16(ff_adpcm_AdaptCoeff1[i] * 4);
      ByteWriter(extradata).putLe16(ff_adpcm_AdaptCoeff2[i] * 4);
    }
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    for (int i = 0; i < channels(); i++) {
      int predictor = 0;
      *dst++ = predictor;
      c->status[i].coeff1 = ff_adpcm_AdaptCoeff1[predictor];
      c->status[i].coeff2 = ff_adpcm_AdaptCoeff2[predictor];
    }
    for (int i = 0; i < channels(); i++) {
      if (c->status[i].idelta < 16) c->status[i].idelta = 16;
      ByteWriter(dst).putLe16(c->status[i].idelta);
    }
    for (int i = 0; i < channels(); i++) c->status[i].sample2 = *samples++;
    for (int i = 0; i < channels(); i++) {
      c->status[i].sample1 = *samples++;
      ByteWriter(dst).putLe16(c->status[i].sample1);
    }
    for (int i = 0; i < channels(); i++)
      ByteWriter(dst).putLe16(c->status[i].sample2);

    if (avctx.trellis > 0) {
      // samples per channel in this block: each byte holds two nibbles, and
      // the 7 bytes per channel of header were already written
      const int n = (avctx.block_align - 7 * channels()) * 2 / channels();
      uint8_t *buf = new uint8_t[2 * n];
      if (!buf) return AVERROR(AVERROR_MEMORY);
      if (channels() == 1) {
        adpcm_compress_trellis(samples, buf, &c->status[0], n, channels());
        for (int i = 0; i < n; i += 2) *dst++ = (buf[i] << 4) | buf[i + 1];
      } else {
        adpcm_compress_trellis(samples, buf, &c->status[0], n, channels());
        adpcm_compress_trellis(samples + 1, buf + n, &c->status[1], n,
                               channels());
        for (int i = 0; i < n; i++) *dst++ = (buf[i] << 4) | buf[n + i];
      }
      delete[] buf;
    } else {
      for (int i = 7 * channels(); i < avctx.block_align; i++) {
        int nibble;
        nibble = adpcm_ms_compress_sample(&c->status[0], *samples++) << 4;
        nibble |= adpcm_ms_compress_sample(&c->status[st], *samples++);
        *dst++ = nibble;
      }
    } /* End of CASE */
    return AV_OK;
  }
};

class EncoderADPCM_SWF : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_SWF() {
    setCodecID(AV_CODEC_ID_ADPCM_SWF);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    if (avctx.sample_rate != 11025 && avctx.sample_rate != 22050 &&
        avctx.sample_rate != 44100) {
      av_log(avctx, AV_LOG_ERROR,
             "Sample rate must be 11025, "
             "22050 or 44100\n");
      return AVERROR(AVERROR_INVALID);
    }
    avctx.frame_size = 4096; /* Hardcoded according to the SWF spec. */
    avctx.block_align =
        (2 + channels() * (22 + 4 * (avctx.frame_size - 1)) + 7) / 8;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int n = frame->nb_samples - 1;
    BitWriter pb(dst, pkt_size);
    pb.setMsbFirst(true);  // SWF bit fields are most significant bit first

    /* NB: This is safe as we don't have AV_CODEC_CAP_SMALL_LAST_FRAME. */
    av_assert(n == 4095);

    // store AdpcmCodeSize
    pb.put(2, 2);  // set 4-bit flash adpcm format

    // init the encoder state
    for (int i = 0; i < channels(); i++) {
      // clip step so it fits 6 bits
      c->status[i].step_index = av_clip_uintp2(c->status[i].step_index, 6);
      pb.putSigned(16, samples[i]);
      pb.put(6, c->status[i].step_index);
      c->status[i].prev_sample = samples[i];
    }

    if (avctx.trellis > 0) {
      uint8_t buf[8190 /* = 2 * n */];
      adpcm_compress_trellis(samples + channels(), buf, &c->status[0], n,
                             channels());
      if (channels() == 2)
        adpcm_compress_trellis(samples + channels() + 1, buf + n, &c->status[1],
                               n, channels());
      for (int i = 0; i < n; i++) {
        pb.put(4, buf[i]);
        if (channels() == 2) pb.put(4, buf[n + i]);
      }
    } else {
      for (int i = 1; i < frame->nb_samples; i++) {
        pb.put(4, adpcm_ima_compress_sample(&c->status[0], samples[channels() * i]));
        if (channels() == 2)
          pb.put(4, adpcm_ima_compress_sample(&c->status[1], samples[2 * i + 1]));
      }
    }
    pb.flush();
    return AV_OK;
  }
};

class EncoderADPCM_YAMAHA : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_YAMAHA() {
    setCodecID(AV_CODEC_ID_ADPCM_YAMAHA);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = s->block_size * 2 / channels();
    avctx.block_align = s->block_size;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    int n = frame->nb_samples / 2;
    if (avctx.trellis > 0) {
      uint8_t *buf = new uint8_t[2 * n * 2];
      if (!buf) return AVERROR(AVERROR_MEMORY);
      n *= 2;
      if (channels() == 1) {
        adpcm_compress_trellis(samples, buf, &c->status[0], n, channels());
        for (int i = 0; i < n; i += 2) *dst++ = buf[i] | (buf[i + 1] << 4);
      } else {
        adpcm_compress_trellis(samples, buf, &c->status[0], n, channels());
        adpcm_compress_trellis(samples + 1, buf + n, &c->status[1], n,
                               channels());
        for (int i = 0; i < n; i++) *dst++ = buf[i] | (buf[n + i] << 4);
      }
      delete[] buf;
    } else
      for (n *= channels(); n > 0; n--) {
        int nibble;
        nibble = adpcm_yamaha_compress_sample(&c->status[0], *samples++);
        nibble |= adpcm_yamaha_compress_sample(&c->status[st], *samples++) << 4;
        *dst++ = nibble;
      }
    return AV_OK;
  }
};

class EncoderADPCM_IMA_APM : public ADPCMEncoder {
 public:
  EncoderADPCM_IMA_APM() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_APM);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = s->block_size * 2 / channels();
    avctx.block_align = s->block_size;

    if (!(avctx.extradata =
              new uint8_t[28 + AV_INPUT_BUFFER_PADDING_SIZE]()))
      return AVERROR(AVERROR_MEMORY);
    avctx.extradata_size = 28;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    NibbleWriter pb{dst};

    av_assert(avctx.trellis == 0);

    for (int n = frame->nb_samples / 2; n > 0; n--) {
      for (int ch = 0; ch < channels(); ch++) {
        pb.put(
                 adpcm_ima_qt_compress_sample(c->status + ch, *samples++));
        pb.put(
                 adpcm_ima_qt_compress_sample(c->status + ch, samples[st]));
      }
      samples += channels();
    }

    return AV_OK;
  }
};

class EncoderADPCM_IMA_AMV : public ADPCMEncoderTrellis {
 public:
  EncoderADPCM_IMA_AMV() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_AMV);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    if (avctx.sample_rate != 22050) {
      av_log(avctx, AV_LOG_ERROR, "Sample rate must be 22050\n");
      return AVERROR(AVERROR_INVALID);
    }

    if (channels() != 1) {
      av_log(avctx, AV_LOG_ERROR, "Only mono is supported\n");
      return AVERROR(AVERROR_INVALID);
    }

    avctx.frame_size = s->block_size;
    avctx.block_align = 8 + (FFALIGN(avctx.frame_size, 2) / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    av_assert(channels() == 1);

    c->status[0].prev_sample = *samples;
    ByteWriter(dst).putLe16(c->status[0].prev_sample);
    ByteWriter(dst).putByte(c->status[0].step_index);
    ByteWriter(dst).putByte(0);
    ByteWriter(dst).putLe32(avctx.frame_size);

    if (avctx.trellis > 0) {
      const int n = frame->nb_samples >> 1;
      uint8_t *buf = new uint8_t[2 * n];

      if (!buf) return AVERROR(AVERROR_MEMORY);

      adpcm_compress_trellis(samples, buf, &c->status[0], 2 * n, channels());
      for (int i = 0; i < n; i++)
        ByteWriter(dst).putByte((buf[2 * i] << 4) | buf[2 * i + 1]);

      samples += 2 * n;
      delete[] buf;
    } else
      for (int n = frame->nb_samples >> 1; n > 0; n--) {
        int nibble;
        nibble = adpcm_ima_compress_sample(&c->status[0], *samples++) << 4;
        nibble |= adpcm_ima_compress_sample(&c->status[0], *samples++) & 0x0F;
        ByteWriter(dst).putByte(nibble);
      }

    if (avctx.frame_size & 1) {
      int nibble = adpcm_ima_compress_sample(&c->status[0], *samples++) << 4;
      ByteWriter(dst).putByte(nibble);
    }
    return AV_OK;
  }
};

class EncoderADPCM_ARGO : public ADPCMEncoder {
 public:
  EncoderADPCM_ARGO() {
    setCodecID(AV_CODEC_ID_ADPCM_ARGO);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }

  int adpcm_argo_compress_nibble(const ADPCMChannelStatus *cs, int16_t s,
                                 int shift, int flag) {
    int nibble;

    if (flag)
      nibble = 4 * s - 8 * cs->sample1 + 4 * cs->sample2;
    else
      nibble = 4 * s - 4 * cs->sample1;

    return (nibble >> shift) & 0x0F;
  }

  int16_t ff_adpcm_argo_expand_nibble(ADPCMChannelStatus *cs, int nibble,
                                      int shift, int flag) {
    int sample = sign_extend(nibble, 4) * (1 << shift);

    if (flag)
      sample += (8 * cs->sample1) - (4 * cs->sample2);
    else
      sample += 4 * cs->sample1;

    sample = av_clip_int16(sample >> 2);

    cs->sample2 = cs->sample1;
    cs->sample1 = sample;

    return sample;
  }

  /**
   * Quantizes one block of 32 samples. When out is not null, it receives the
   * control byte followed by 16 nibble pairs, most significant nibble first,
   * which is the byte layout the decoder reads.
   */
  int64_t adpcm_argo_compress_block(ADPCMChannelStatus *cs, uint8_t *out,
                                    const int16_t *samples, int nsamples,
                                    int shift, int flag) {
    int64_t error = 0;
    uint8_t nibbles[32] = {0};

    for (int n = 0; n < nsamples; n++) {
      /* Compress the nibble, then expand it to see how much precision we've
       * lost. */
      int nibble = adpcm_argo_compress_nibble(cs, samples[n], shift, flag);
      int16_t sample = ff_adpcm_argo_expand_nibble(cs, nibble, shift, flag);

      error += abs(samples[n] - sample);
      nibbles[n] = (uint8_t)nibble;
    }

    if (out) {
      // control byte: shift - 2 in the high nibble, flag in bit 2
      out[0] = (uint8_t)(((shift - 2) << 4) | (!!flag << 2));
      for (int n = 0; n < 16; n++) {
        out[1 + n] = (uint8_t)((nibbles[2 * n] << 4) | nibbles[2 * n + 1]);
      }
    }

    return error;
  }

 protected:
  int adpcm_encode_init_impl() {
    avctx.frame_size = 32;
    avctx.block_align = 17 * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    av_assert(frame->nb_samples == 32);

    for (int ch = 0; ch < channels(); ch++) {
      int64_t error = INT64_MAX, tmperr = INT64_MAX;
      int shift = 2, flag = 0;
      int saved1 = c->status[ch].sample1;
      int saved2 = c->status[ch].sample2;

      /* Find the optimal coefficients, bail early if we find a perfect
       * result. */
      for (int s = 2; s < 18 && tmperr != 0; s++) {
        for (int f = 0; f < 2 && tmperr != 0; f++) {
          c->status[ch].sample1 = saved1;
          c->status[ch].sample2 = saved2;
          tmperr = adpcm_argo_compress_block(
              c->status + ch, NULL, samples_p[ch], frame->nb_samples, s, f);
          if (tmperr < error) {
            shift = s;
            flag = f;
            error = tmperr;
          }
        }
      }

      /* Now actually do the encode. Each channel occupies 17 bytes. */
      c->status[ch].sample1 = saved1;
      c->status[ch].sample2 = saved2;
      adpcm_argo_compress_block(c->status + ch, dst + ch * 17,
                                samples_p[ch], frame->nb_samples, shift, flag);
    }

    return AV_OK;
  }
};

class EncoderADPCM_IMA_WS : public ADPCMEncoder {
 public:
  EncoderADPCM_IMA_WS() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_WS);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }

 protected:
  int adpcm_encode_init_impl() {
    /* each 16 bits sample gives one nibble */
    avctx.frame_size = s->block_size * 2 / channels();
    avctx.block_align = s->block_size;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    NibbleWriter pb{dst};

    av_assert(avctx.trellis == 0);
    for (int n = frame->nb_samples / 2; n > 0; n--) {
      /* stereo: 1 byte (2 samples) for left, 1 byte for right */
      for (int ch = 0; ch < channels(); ch++) {
        int t1, t2;
        t1 = adpcm_ima_compress_sample(&c->status[ch], *samples++);
        t2 = adpcm_ima_compress_sample(&c->status[ch], samples[st]);
        pb.put( t2);
        pb.put( t1);
      }
      samples += channels();
    }
    return AV_OK;
  }
};

/**
 * @brief PlayStation ADPCM (VAG style) encoder. Each packet holds one 16 byte
 * block per channel, which encodes 28 samples. Every block picks the filter
 * and shift pair with the lowest error, and the history is tracked on the
 * same unclipped values the decoder uses.
 */
class EncoderADPCM_PSX : public ADPCMEncoder {
 public:
  EncoderADPCM_PSX() {
    setCodecID(AV_CODEC_ID_ADPCM_PSX);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = 28;
    avctx.block_align = 16 * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != 28) return AVERROR(AVERROR_INVALID);
    for (int ch = 0; ch < channels(); ch++) {
      encodeBlock(&c->status[ch], samples_p[ch], dst + ch * 16);
    }
    return AV_OK;
  }
  void encodeBlock(ADPCMChannelStatus *cs, const int16_t *in, uint8_t *out) {
    long long best_err = -1;
    int best_nib[28] = {0};
    int best_filter = 0, best_shift = 0, best_s1 = 0, best_s2 = 0;

    for (int filter = 0; filter < 5; filter++) {
      for (int shift = 0; shift <= 12; shift++) {
        int nib[28];
        int s1 = cs->sample1, s2 = cs->sample2;
        long long err = 0;
        for (int n = 0; n < 28; n++) {
          int pred = (s1 * xa_adpcm_table[filter][0] +
                      s2 * xa_adpcm_table[filter][1]) / 64;
          int base = ((in[n] - pred) * (1 << shift)) / 4096;
          int best_n = 0, best_e = 0x7fffffff, best_u = 0;
          for (int cand = base - 1; cand <= base + 1; cand++) {
            int v = cand < -8 ? -8 : (cand > 7 ? 7 : cand);
            // same reconstruction as DecoderADPCM_PSX
            int unclipped = pred + ((v * 4096) >> shift);
            int e = in[n] - av_clip_int16(unclipped);
            if (e < 0) e = -e;
            if (e < best_e) {
              best_e = e;
              best_n = v;
              best_u = unclipped;
            }
          }
          nib[n] = best_n;
          err += (long long)best_e * best_e;
          s2 = s1;
          s1 = best_u;
        }
        if (best_err < 0 || err < best_err) {
          best_err = err;
          best_filter = filter;
          best_shift = shift;
          best_s1 = s1;
          best_s2 = s2;
          memcpy(best_nib, nib, sizeof(nib));
        }
      }
    }

    out[0] = (uint8_t)((best_filter << 4) | best_shift);
    out[1] = 0;  // flag: regular sample data
    for (int k = 0; k < 14; k++) {
      out[2 + k] = (uint8_t)((best_nib[2 * k] & 0x0F) |
                             ((best_nib[2 * k + 1] & 0x0F) << 4));
    }
    cs->sample1 = best_s1;
    cs->sample2 = best_s2;
  }
};

/**
 * @brief IMA ADPCM with a 4 byte per channel header (DK4). The header holds
 * the first sample and the step index, followed by IMA nibbles. A packet
 * encodes 1025 samples per channel.
 */
class EncoderADPCM_IMA_DK4 : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1025;

  EncoderADPCM_IMA_DK4() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_DK4);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }


 protected:
  int adpcm_encode_init_impl() {
    // the decoder only supports mono and stereo
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = 4 * channels() + (FRAME_SIZE - 1) * channels() / 2;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;

    // header: first sample (le16) and step index (le16) per channel
    for (int ch = 0; ch < nch; ch++) {
      ADPCMChannelStatus *cs = &c->status[ch];
      int16_t first = samples[ch];
      cs->prev_sample = first;
      cs->step_index = 0;
      *out++ = first & 0xFF;
      *out++ = (first >> 8) & 0xFF;
      *out++ = 0;
      *out++ = 0;
    }

    // nibbles, in the order the decoder consumes them
    if (nch == 2) {
      for (int t = 1; t < FRAME_SIZE; t++) {
        uint8_t left = adpcm_ima_compress_sample(&c->status[0], samples[t * 2]);
        uint8_t right =
            adpcm_ima_compress_sample(&c->status[1], samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 1; t < FRAME_SIZE; t += 2) {
        uint8_t hi = adpcm_ima_compress_sample(&c->status[0], samples[t]);
        uint8_t lo = adpcm_ima_compress_sample(&c->status[0], samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
};

/**
 * @brief Yamaha ADPCM with planar output as used by AICA (Dreamcast). Each
 * channel is stored as a contiguous run of bytes, low nibble first.
 */
class EncoderADPCM_AICA : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;

  EncoderADPCM_AICA() {
    setCodecID(AV_CODEC_ID_ADPCM_AICA);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }


 protected:
  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    for (int ch = 0; ch < channels(); ch++) {
      uint8_t *out = dst + ch * (FRAME_SIZE / 2);
      for (int k = 0; k < FRAME_SIZE / 2; k++) {
        uint8_t lo = adpcm_yamaha_compress_sample(&c->status[ch],
                                                  samples_p[ch][2 * k]);
        uint8_t hi = adpcm_yamaha_compress_sample(&c->status[ch],
                                                  samples_p[ch][2 * k + 1]);
        out[k] = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
};

/**
 * @brief OKI / MSM6258 ADPCM. The predictor works on 12 bit values and the
 * step table is the OKI table, so the IMA encoder cannot be reused directly.
 */
class EncoderADPCM_IMA_OKI : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;

  EncoderADPCM_IMA_OKI() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_OKI);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  // picks the nibble closest to the input and advances the state exactly as
  // DecoderADPCM_IMA_OKI::adpcm_ima_oki_expand_nibble does
  uint8_t quantize(int ch, int16_t sample) {
    ADPCMChannelStatus *cs = &c->status[ch];
    int target = sample >> 4;
    int diff = target - cs->predictor;
    int step = oki_step_table[cs->step_index];
    int mag = diff < 0 ? -diff : diff;

    int best = 0, best_e = 0x7fffffff;
    for (int d = 0; d < 8; d++) {
      int rec = ((2 * d + 1) * step) >> 3;
      int e = mag > rec ? mag - rec : rec - mag;
      if (e < best_e) {
        best_e = e;
        best = d;
      }
    }
    int nibble = best | (diff < 0 ? 8 : 0);

    int rec = ((2 * best + 1) * step) >> 3;
    cs->predictor = av_clip_intp2(cs->predictor + (nibble & 8 ? -rec : rec), 11);
    cs->step_index =
        av_clip(cs->step_index + ff_adpcm_index_table[nibble], 0, 48);
    return (uint8_t)nibble;
  }
};

/**
 * @brief EA SEAD IMA encoder: stateful 4-bit IMA with a shift-6 reconstruction
 * (see DecoderADPCM_IMA_EA_SEAD). Two nibbles per byte, high nibble first;
 * stereo packs one sample per channel per byte.
 */
class EncoderADPCM_IMA_EA_SEAD : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_EA_SEAD() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_EA_SEAD);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 6);
  }
};

/**
 * @brief IMA ACORN encoder. Same 4 byte per channel header as ISS, but the
 * stereo nibbles are swapped: the left sample is in the low nibble.
 */
class EncoderADPCM_IMA_ACORN : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_ACORN() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_ACORN);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = 4 * channels() + (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *nib = dst + 4 * nch;
    memset(dst, 0, avctx.block_align);

    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      dst[ch * 4 + 0] = first & 0xFF;
      dst[ch * 4 + 1] = (first >> 8) & 0xFF;
      dst[ch * 4 + 2] = 0;
      dst[ch * 4 + 3] = 0;
    }

    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        nib[t] = left | (right << 4);
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t first = quantize(0, samples[t]);
        uint8_t second = quantize(0, samples[t + 1]);
        nib[t / 2] = first | (second << 4);
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA DAT4 encoder. Planar layout: each channel has a 4 byte unused
 * header followed by FRAME_SIZE/2 bytes of nibbles (high nibble first). The
 * decoder does not reset its state per packet, so neither does the encoder.
 */
class EncoderADPCM_IMA_DAT4 : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_DAT4() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_DAT4);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > ADPCM_MAX_CHANNELS)
      return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);
    const int chunk = 4 + FRAME_SIZE / 2;
    for (int ch = 0; ch < nch; ch++) {
      uint8_t *out = dst + ch * chunk + 4;
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(ch, samples[t * nch + ch]);
        uint8_t lo = quantize(ch, samples[(t + 1) * nch + ch]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief AGM encoder. Header per packet: le16 predictor and le16 step per
 * channel. Each byte holds one time step: the low nibble is channel 0 and the
 * high nibble channel 1 (mono: first sample low, second high). The nibble
 * search mirrors DecoderADPCM_AGM::adpcm_agm_expand_nibble exactly.
 */
class EncoderADPCM_AGM : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_AGM() {
    setCodecID(AV_CODEC_ID_ADPCM_AGM);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    // header: predictors (first samples), then steps (minimum 127)
    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step = 127;
      dst[ch * 2] = first & 0xFF;
      dst[ch * 2 + 1] = ((uint16_t)first >> 8) & 0xFF;
      dst[2 * nch + ch * 2] = 127;
      dst[2 * nch + ch * 2 + 1] = 0;
    }

    uint8_t *out = dst + 4 * nch;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t ch0 = quantize(0, samples[t * 2]);
        uint8_t ch1 = quantize(1, samples[t * 2 + 1]);
        *out++ = ch0 | (ch1 << 4);
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t first = quantize(0, samples[t]);
        uint8_t second = quantize(0, samples[t + 1]);
        *out++ = first | (second << 4);
      }
    }
    return AV_OK;
  }
  // mirrors DecoderADPCM_AGM::adpcm_agm_expand_nibble without changing state
  static int agm_reconstruct(int pred, int step0, int nibble, int *next_step) {
    int delta = nibble & 7;
    int step = step0;
    int add = (delta * 2 + 1) * step;
    if (add < 0) add = add + 7;
    if ((nibble & 8) == 0)
      pred = av_clip(pred + (add >> 3), -32767, 32767);
    else
      pred = av_clip(pred - (add >> 3), -32767, 32767);

    switch (delta) {
      case 7:
        step *= 0x99;
        break;
      case 6:
        *next_step = av_clip(step0 * 2, 127, 24576);
        return pred;
      case 5:
        step *= 0x66;
        break;
      case 4:
        step *= 0x4d;
        break;
      default:
        step *= 0x39;
        break;
    }
    if (step < 0) step += 0x3f;
    *next_step = av_clip(step >> 6, 127, 24576);
    return pred;
  }

  uint8_t quantize(int ch, int16_t target) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_step = 127;
    for (int nibble = 0; nibble < 16; nibble++) {
      int next_step = cs->step;
      int pred = agm_reconstruct(cs->predictor, cs->step, nibble, &next_step);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = nibble;
        best_pred = pred;
        best_step = next_step;
      }
    }
    cs->predictor = best_pred;
    cs->step = best_step;
    return (uint8_t)best;
  }
};

/**
 * @brief MTAF encoder (even channel counts). Each channel pair starts with a
 * 16 byte header: 4 unused bytes, le16 step for each channel, le16 predictor
 * for the first channel, 2 unused bytes, le16 predictor for the second, 2
 * unused bytes. Then FRAME_SIZE/2 bytes for each channel (low nibble first).
 * The nibble search mirrors DecoderADPCM_MTAF::adpcm_mtaf_expand_nibble.
 */
class EncoderADPCM_MTAF : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel
  static const int HEADER = 16;

  EncoderADPCM_MTAF() {
    setCodecID(AV_CODEC_ID_ADPCM_MTAF);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    // the decoder pairs channels, so only even channel counts up to 8 work
    if (channels() < 2 || channels() > 8 || (channels() & 1))
      return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (channels() / 2) * (HEADER + FRAME_SIZE);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    uint8_t *block = dst;
    for (int ch = 0; ch < nch; ch += 2) {
      uint8_t *h = block;
      int16_t first0 = samples[ch];
      int16_t first1 = samples[ch + 1];
      s->status[ch].predictor = first0;
      s->status[ch].step = 0;
      s->status[ch + 1].predictor = first1;
      s->status[ch + 1].step = 0;
      // header: steps (0), predictors at offsets 8 and 12
      h[4] = 0;
      h[5] = 0;
      h[6] = 0;
      h[7] = 0;
      h[8] = first0 & 0xFF;
      h[9] = ((uint16_t)first0 >> 8) & 0xFF;
      h[12] = first1 & 0xFF;
      h[13] = ((uint16_t)first1 >> 8) & 0xFF;

      uint8_t *out = block + HEADER;
      for (int c = ch; c < ch + 2; c++) {
        for (int t = 0; t < FRAME_SIZE; t += 2) {
          uint8_t lo = quantize(c, samples[t * nch + c]);
          uint8_t hi = quantize(c, samples[(t + 1) * nch + c]);
          *out++ = lo | (hi << 4);
        }
      }
      block += HEADER + FRAME_SIZE;
    }
    return AV_OK;
  }
  // mirrors DecoderADPCM_MTAF::adpcm_mtaf_expand_nibble without changing state
  uint8_t quantize(int ch, int16_t target) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_step = 0;
    for (int nibble = 0; nibble < 16; nibble++) {
      int pred = av_clip_int16(cs->predictor + mtaf_stepsize[cs->step][nibble]);
      int next_step = av_clip_uintp2(cs->step + ff_adpcm_index_table[nibble], 5);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = nibble;
        best_pred = pred;
        best_step = next_step;
      }
    }
    cs->predictor = best_pred;
    cs->step = best_step;
    return (uint8_t)best;
  }
};

/**
 * @brief DTK encoder (stereo only). A 32 byte unit holds 28 samples per
 * channel: byte 0 is the channel 0 header, byte 1 the channel 1 header, bytes
 * 4..31 carry one sample of each channel (low nibble channel 0, high nibble
 * channel 1). Header = predictor selector (high nibble) and shift (low nibble).
 * State carries across packets. Each unit tries every predictor and shift and
 * keeps the combination with the smallest squared error.
 */
class EncoderADPCM_DTK : public ADPCMEncoder {
 public:
  static const int UNIT_SAMPLES = 28;
  static const int UNIT_BYTES = 32;
  static const int UNITS = 36;
  static const int FRAME_SIZE = UNIT_SAMPLES * UNITS;  // 1008 per channel

  EncoderADPCM_DTK() {
    setCodecID(AV_CODEC_ID_ADPCM_DTK);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() != 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = UNITS * UNIT_BYTES;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);
    for (int unit = 0; unit < UNITS; unit++) {
      uint8_t *u = dst + unit * UNIT_BYTES;
      for (int ch = 0; ch < 2; ch++) {
        int header = encodeUnit(ch, unit * UNIT_SAMPLES);
        u[ch] = (uint8_t)header;
        for (int k = 0; k < UNIT_SAMPLES; k++) {
          // nibbles were stored in unit_nibbles_ by encodeUnit()
          u[4 + k] |= (uint8_t)((unit_nibbles_[k] & 0x0F) << (ch * 4));
        }
      }
    }
    return AV_OK;
  }
  int unit_nibbles_[UNIT_SAMPLES];

  // decoder's predictor for selector p
  static int predict(int p, int s1, int s2) {
    switch (p) {
      case 1:
        return s1 * 0x3c;
      case 2:
        return s1 * 0x73 - s2 * 0x34;
      case 3:
        return s1 * 0x62 - s2 * 0x37;
      default:
        return 0;
    }
  }

  // Encodes one unit of one channel, leaves its nibbles in unit_nibbles_,
  // commits the state and returns the header byte.
  int encodeUnit(int ch, int start) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int64_t best_err = INT64_MAX;
    int best_header = 0;
    int best_nib[UNIT_SAMPLES];
    int best_s1 = cs->sample1, best_s2 = cs->sample2;
    for (int p = 0; p < 4; p++) {
      for (int sh = 0; sh <= 12; sh++) {
        int s1 = cs->sample1, s2 = cs->sample2;
        int nib[UNIT_SAMPLES];
        int64_t err = 0;
        for (int k = 0; k < UNIT_SAMPLES; k++) {
          int target = samples[(start + k) * 2 + ch];
          int prev = av_clip_intp2((predict(p, s1, s2) + 0x20) >> 6, 21);
          int best_n = 0, best_e = 0x7fffffff, best_sd = 0;
          for (int n = -8; n <= 7; n++) {
            int sampledat = ((n * (1 << 12)) >> sh) * (1 << 6) + prev;
            int out = av_clip_int16(sampledat >> 6);
            int e = out > target ? out - target : target - out;
            if (e < best_e) {
              best_e = e;
              best_n = n;
              best_sd = sampledat;
            }
          }
          nib[k] = best_n;
          err += (int64_t)best_e * best_e;
          s2 = s1;
          s1 = best_sd;
        }
        if (err < best_err) {
          best_err = err;
          best_header = (p << 4) | sh;
          memcpy(best_nib, nib, sizeof(nib));
          best_s1 = s1;
          best_s2 = s2;
        }
      }
    }
    for (int k = 0; k < UNIT_SAMPLES; k++) unit_nibbles_[k] = best_nib[k];
    cs->sample1 = best_s1;
    cs->sample2 = best_s2;
    return best_header;
  }
};

/**
 * @brief LucasArts ZORK encoder. One byte per sample, interleaved, with the
 * predictor and step index carried across packets. Every byte value is tried
 * against the decoder's exact expansion and the closest reconstruction wins.
 */
class EncoderADPCM_ZORK : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_ZORK() {
    setCodecID(AV_CODEC_ID_ADPCM_ZORK);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = FRAME_SIZE * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    for (int t = 0; t < FRAME_SIZE * nch; t++) {
      dst[t] = quantize(t % nch, samples[t]);
    }
    return AV_OK;
  }
  // mirrors DecoderADPCM_ZORK::adpcm_zork_expand_nibble without touching the
  // state; returns the reconstructed sample and the step index it leads to
  static int zork_reconstruct(int predictor, int step_index, uint8_t nibble,
                              int *next_index) {
    uint32_t lookup_sample = ff_adpcm_step_table[step_index];
    int32_t sample = 0;
    if (nibble & 0x40) sample += lookup_sample;
    if (nibble & 0x20) sample += lookup_sample >> 1;
    if (nibble & 0x10) sample += lookup_sample >> 2;
    if (nibble & 0x08) sample += lookup_sample >> 3;
    if (nibble & 0x04) sample += lookup_sample >> 4;
    if (nibble & 0x02) sample += lookup_sample >> 5;
    if (nibble & 0x01) sample += lookup_sample >> 6;
    if (nibble & 0x80) sample = -sample;
    sample += predictor;
    *next_index = av_clip(step_index + zork_index_table[(nibble >> 4) & 7], 0, 88);
    return av_clip_int16(sample);
  }

  uint8_t quantize(int ch, int16_t target) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_index = 0;
    for (int b = 0; b < 256; b++) {
      int next_index = 0;
      int pred = zork_reconstruct(cs->predictor, cs->step_index, (uint8_t)b,
                                  &next_index);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = b;
        best_pred = pred;
        best_index = next_index;
      }
    }
    cs->predictor = best_pred;
    cs->step_index = best_index;
    return (uint8_t)best;
  }
};

/**
 * @brief Microsoft XMD encoder. Blocks of 32 samples per channel, 21 bytes
 * each: le16 history[1], le16 history[0], le16 scale, then 15 bytes of signed
 * nibble pairs. The first two samples are sent raw; the rest are residuals
 * against the decoder's fixed predictor, closed-loop over the decoded values.
 */
class EncoderADPCM_XMD : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel
  static const int BLOCK = 32;
  static const int BLOCK_BYTES = 21;

  EncoderADPCM_XMD() {
    setCodecID(AV_CODEC_ID_ADPCM_XMD);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / BLOCK) * BLOCK_BYTES * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    for (int block = 0; block < FRAME_SIZE / BLOCK; block++) {
      for (int ch = 0; ch < nch; ch++) {
        encodeBlock(out, ch, block * BLOCK, nch);
        out += BLOCK_BYTES;
      }
    }
    return AV_OK;
  }
  // x(k) returns the k-th sample of this block for channel ch
  void encodeBlock(uint8_t *out, int ch, int start, int nch) {
    int x[BLOCK];
    for (int k = 0; k < BLOCK; k++) x[k] = samples[(start + k) * nch + ch];

    // open-loop residual estimate sets the scale
    int maxr = 1;
    for (int k = 2; k < BLOCK; k++) {
      int pred = (x[k - 1] * 3667 - x[k - 2] * 1642) >> 11;
      int r = x[k] - pred;
      if (r < 0) r = -r;
      if (r > maxr) maxr = r;
    }
    int scale = (maxr + 6) / 7;
    if (scale < 1) scale = 1;
    if (scale > 0xFFFF) scale = 0xFFFF;

    // header: raw history (decoder takes history[1] = x0, history[0] = x1)
    int16_t h1 = (int16_t)x[0], h0 = (int16_t)x[1];
    out[0] = (uint16_t)h1 & 0xFF;
    out[1] = ((uint16_t)h1 >> 8) & 0xFF;
    out[2] = (uint16_t)h0 & 0xFF;
    out[3] = ((uint16_t)h0 >> 8) & 0xFF;
    out[4] = scale & 0xFF;
    out[5] = (scale >> 8) & 0xFF;

    uint8_t *nib = out + 6;
    memset(nib, 0, 15);
    for (int n = 0; n < 15; n++) {
      int nibbles[2];
      for (int j = 0; j < 2; j++) {
        int k = 2 + n * 2 + j;
        int pred = (h0 * 3667 - h1 * 1642) >> 11;
        int q = (x[k] - pred) / scale;
        if ((x[k] - pred) % scale * 2 >= scale) q += (x[k] >= pred) ? 1 : -1;
        if (q < -8) q = -8;
        if (q > 7) q = 7;
        nibbles[j] = q & 0x0F;
        int16_t decoded = (int16_t)(q * scale + pred);
        h1 = h0;
        h0 = decoded;
      }
      nib[n] = (uint8_t)(nibbles[0] | (nibbles[1] << 4));
    }
  }
};

/**
 * @brief IMA CUNNING encoder (planar). No header: channel 0 has FRAME_SIZE/2
 * bytes (low nibble first), followed by channel 1. The state carries across
 * packets. Every nibble value is tried against the decoder's exact expansion.
 */
class EncoderADPCM_IMA_CUNNING : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_CUNNING() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_CUNNING);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    for (int ch = 0; ch < nch; ch++) {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t lo = quantize(ch, samples[t * nch + ch]);
        uint8_t hi = quantize(ch, samples[(t + 1) * nch + ch]);
        *out++ = (lo & 0x0F) | ((hi & 0x0F) << 4);
      }
    }
    return AV_OK;
  }
  // mirrors DecoderADPCM_IMA_CUNNING::adpcm_ima_cunning_expand_nibble
  static int cunning_reconstruct(int predictor, int step_index, int nibble,
                                 int *next_index) {
    nibble = sign_extend(nibble & 0xF, 4);
    const int step = ima_cunning_step_table[step_index];
    *next_index = av_clip(step_index + ima_cunning_index_table[abs(nibble)], 0, 60);
    return av_clip_int16(predictor + step * nibble);
  }

  uint8_t quantize(int ch, int16_t target) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_index = 0;
    for (int v = 0; v < 16; v++) {
      int next_index = 0;
      int pred = cunning_reconstruct(cs->predictor, cs->step_index, v, &next_index);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = v;
        best_pred = pred;
        best_index = next_index;
      }
    }
    cs->predictor = best_pred;
    cs->step_index = best_index;
    return (uint8_t)best;
  }
};

/**
 * @brief IMA MTF encoder. Each byte holds one nibble per channel for a pair of
 * samples: the high nibble is the earlier sample, the low nibble the later one.
 * Stereo emits the channel 0 byte before the channel 1 byte. The state carries
 * across packets. Every nibble is tried against the decoder's expansion.
 */
class EncoderADPCM_IMA_MTF : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_MTF() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_MTF);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    for (int t = 0; t < FRAME_SIZE; t += 2) {
      for (int ch = 0; ch < nch; ch++) {
        uint8_t hi = quantize(ch, samples[t * nch + ch]);
        uint8_t lo = quantize(ch, samples[(t + 1) * nch + ch]);
        *out++ = (uint8_t)((hi << 4) | lo);
      }
    }
    return AV_OK;
  }
  // mirrors DecoderADPCM_IMA_MTF::adpcm_ima_mtf_expand_nibble
  static int mtf_reconstruct(int predictor, int step_index, int nibble,
                             int *next_index) {
    const int step = ff_adpcm_step_table[step_index];
    const int delta = step * (2 * nibble - 15);
    *next_index = av_clip(step_index + mtf_index_table[nibble], 0, 88);
    return av_clip_int16((predictor + delta) >> 4);
  }

  uint8_t quantize(int ch, int16_t target) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_index = 0;
    for (int v = 0; v < 16; v++) {
      int next_index = 0;
      int pred = mtf_reconstruct(cs->predictor, cs->step_index, v, &next_index);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = v;
        best_pred = pred;
        best_index = next_index;
      }
    }
    cs->predictor = best_pred;
    cs->step_index = best_index;
    return (uint8_t)best;
  }
};

/**
 * @brief Sound Blaster Pro ADPCM encoder for SBPRO_2 (mono or stereo), SBPRO_3
 * (mono only) and SBPRO_4 (mono or stereo). Mirrors DecoderADPCM_SBPRO_X.
 *
 * The decoder takes the first sample of each channel from one raw byte in the
 * first packet and reads the rest of the packet as packed nibbles/bit fields.
 * The packet size rule is exact, so the first packet holds the largest sample
 * count that fits in one frame (a "variable first frame"). Samples that do not
 * fit are carried over (at most spb - 1 per channel) to the next packet, so the
 * stream stays continuous. Later packets hold frame_ samples per channel.
 */
class EncoderADPCM_SBPRO_X : public ADPCMEncoder {
 public:
  explicit EncoderADPCM_SBPRO_X(AVCodecID id) {
    setCodecID(id);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }


  int packetSize(const AVFrame *frame) {
    return started() ? avctx.block_align : firstPacketBytes();
  }


 protected:

  int adpcm_encode_init_impl() {
    const int ch = channels();
    if (!(ch == 1 || (ch == 2 && codecID() != AV_CODEC_ID_ADPCM_SBPRO_3)))
      return AVERROR(AVERROR_INVALID);
    frame_ = frameSizeFor(codecID());
    if ((frame_ * ch) % samplesPerByte() != 0)
      return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    carry_ = 0;
    avctx.frame_size = frame_;
    avctx.block_align = frame_ * ch / samplesPerByte();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != frame_) return AVERROR(AVERROR_INVALID);
    const int ch = channels();
    const int spb = samplesPerByte();
    const bool first = !started();
    // samples per channel taken from the work buffer (carry + frame)
    const int emit = first ? firstPacketSamples() : frame_;
    uint8_t *out = dst;
    int t0 = 0;
    if (first) {
      for (int c = 0; c < ch; c++) {
        int b = ((sampleAt(c, 0) + 64) >> 7) + 0x80;
        *out++ = (uint8_t)(b < 0 ? 0 : b > 255 ? 255 : b);
        s->status[c].predictor = 0;
        s->status[c].step = 0;
      }
      s->status[0].step_index = 1;  // the decoder's "started" flag
      t0 = 1;
    }
    // packed body: values are interleaved (time major), value v of the packet
    // goes to channel v % ch and to bit field v % spb of its byte
    int v = 0;
    unsigned acc = 0;
    for (int t = t0; t < emit; t++) {
      for (int c = 0; c < ch; c++, v++) {
        const int pos = v % spb;
        const int size = valueSize(pos);
        uint8_t nib = quantize(c, sampleAt(c, t), size, shift());
        acc = (acc << size) | nib;
        if (pos == spb - 1) {
          *out++ = (uint8_t)acc;
          acc = 0;
        }
      }
    }
    assert(out - dst == pkt_size);

    // keep the samples that did not fit for the next packet
    const int carry_new = carry_ + frame_ - emit;
    assert(carry_new >= 0 && carry_new <= 3);
    int16_t next[2][3];
    for (int c = 0; c < ch; c++)
      for (int j = 0; j < carry_new; j++) next[c][j] = sampleAt(c, emit + j);
    for (int c = 0; c < ch; c++)
      for (int j = 0; j < carry_new; j++) carry_buf_[c][j] = next[c][j];
    carry_ = carry_new;
    return AV_OK;
  }
  int frame_ = 0;  // samples per channel in a full packet
  int carry_ = 0;  // samples per channel kept from the previous frame
  int16_t carry_buf_[2][3] = {{0}};

  static int frameSizeFor(AVCodecID id) {
    return id == AV_CODEC_ID_ADPCM_SBPRO_3 ? 1023 : 1024;
  }

  int samplesPerByte() {
    switch (codecID()) {
      case AV_CODEC_ID_ADPCM_SBPRO_2:
        return 4;
      case AV_CODEC_ID_ADPCM_SBPRO_3:
        return 3;
      default:
        return 2;
    }
  }

  // bits of the value at position pos within a byte
  int valueSize(int pos) {
    switch (codecID()) {
      case AV_CODEC_ID_ADPCM_SBPRO_2:
        return 2;
      case AV_CODEC_ID_ADPCM_SBPRO_3:
        return pos < 2 ? 3 : 2;
      default:
        return 4;
    }
  }

  // mirrors the decoder: SBPRO_2 uses shift 2, the others shift 0
  int shift() { return codecID() == AV_CODEC_ID_ADPCM_SBPRO_2 ? 2 : 0; }

  // the decoder's "started" flag is status[0].step_index
  bool started() { return s->status[0].step_index != 0; }

  // samples per channel in the first packet, including the raw first sample:
  // the decoder gives 1 + (bytes - ch) * spb / ch, so the body count must make
  // the body an exact number of bytes
  int firstPacketSamples() {
    const int ch = channels();
    const int spb = samplesPerByte();
    const int step = spb / ((ch == 2 && spb % 2 == 0) ? 2 : 1);
    const int body = ((frame_ - 1) / step) * step;
    return body + 1;
  }

  int firstPacketBytes() {
    const int ch = channels();
    return ch + (firstPacketSamples() - 1) * ch / samplesPerByte();
  }

  // work buffer: carried samples first, then the interleaved input frame
  int16_t sampleAt(int c, int t) {
    if (t < carry_) return carry_buf_[c][t];
    return samples[(t - carry_) * channels() + c];
  }

  // mirrors DecoderADPCM_SBPRO_X::adpcm_sbpro_expand_nibble
  static void reconstruct(int predictor, int step, int nibble, int size,
                          int shift, int *next_pred, int *next_step) {
    const int sign = nibble & (1 << (size - 1));
    const int delta = nibble & ((1 << (size - 1)) - 1);
    const int diff = delta << (7 + step + shift);
    *next_pred = av_clip(predictor + (sign ? -diff : diff), -16384, 16256);
    *next_step = step;
    if (delta >= 2 * size - 3 && step < 3)
      *next_step = step + 1;
    else if (delta == 0 && step > 0)
      *next_step = step - 1;
  }

  // exhaustive search over all nibbles of the given size
  uint8_t quantize(int ch, int target, int size, int shift) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int best = 0, best_e = 0x7fffffff, best_pred = 0, best_step = 0;
    for (int nib = 0; nib < (1 << size); nib++) {
      int pred = 0, step = 0;
      reconstruct(cs->predictor, cs->step, nib, size, shift, &pred, &step);
      int e = pred > target ? pred - target : target - pred;
      if (e < best_e) {
        best_e = e;
        best = nib;
        best_pred = pred;
        best_step = step;
      }
    }
    cs->predictor = best_pred;
    cs->step = best_step;
    return (uint8_t)best;
  }
};

/**
 * @brief CD-XA ADPCM encoder (mono or stereo). A packet holds 224 samples per
 * channel in ch 128 byte blocks. Each block: 8 header bytes at offset 4 (filter
 * in the high nibble and shift = 12 - low nibble, for each of four groups and
 * each channel), then 112 data bytes at offset 16 (group i, sample j at
 * 16 + i + 4j). Stereo: low nibble left, high nibble right. Mono: each group
 * holds two 28 sample segments, the first in the low nibbles (header 4 + 2i)
 * and the second in the high nibbles (header 5 + 2i). The sample history carries
 * across blocks, and every 28 sample segment searches all filters and shifts.
 */
class EncoderADPCM_XA : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 224;  // samples per channel
  static const int BLOCK = 128;

  EncoderADPCM_XA() {
    setCodecID(AV_CODEC_ID_ADPCM_XA);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = BLOCK * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    int x[28];
    uint8_t nl[28], nr[28];
    for (int b = 0; b < nch; b++) {  // one block per channel
      uint8_t *blk = dst + b * BLOCK;
      if (nch == 1) {
        for (int i = 0; i < 4; i++) {
          const int base = i * 56;
          for (int j = 0; j < 28; j++) x[j] = samples[base + j];
          blk[4 + 2 * i] = encodeSegment(0, x, nl);
          for (int j = 0; j < 28; j++) x[j] = samples[base + 28 + j];
          blk[5 + 2 * i] = encodeSegment(0, x, nr);
          for (int j = 0; j < 28; j++) {
            // first segment in the low nibbles, second in the high nibbles
            blk[16 + i + 4 * j] = (uint8_t)((nl[j] & 0x0F) | ((nr[j] & 0x0F) << 4));
          }
        }
      } else {
        for (int i = 0; i < 4; i++) {
          const int base = b * 112 + i * 28;
          int ctl[2];
          for (int ch = 0; ch < 2; ch++) {
            for (int j = 0; j < 28; j++) x[j] = samples[(base + j) * 2 + ch];
            ctl[ch] = encodeSegment(ch, x, ch == 0 ? nl : nr);
            blk[4 + 2 * i + ch] = (uint8_t)ctl[ch];
          }
          for (int j = 0; j < 28; j++) {
            blk[16 + i + 4 * j] = (uint8_t)((nl[j] & 0x0F) | ((nr[j] & 0x0F) << 4));
          }
        }
      }
    }
    return AV_OK;
  }
  // Searches filter and shift for one 28 sample segment on channel ch, writes
  // the nibbles and commits the history. Returns the header byte.
  int encodeSegment(int ch, const int *x, uint8_t *nib) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int64_t best_err = INT64_MAX;
    int best_h = 0;
    uint8_t best_nib[28];
    int best_s1 = cs->sample1, best_s2 = cs->sample2;

    for (int f = 0; f < 5; f++) {
      for (int sf = 0; sf <= 12; sf++) {
        const int f0 = xa_adpcm_table[f][0];
        const int f1 = xa_adpcm_table[f][1];
        const int shift = 12 - sf;
        int s1 = cs->sample1, s2 = cs->sample2;
        int64_t err = 0;
        uint8_t nb[28];
        for (int j = 0; j < 28; j++) {
          const int pred = (s1 * f0 + s2 * f1 + 32) >> 6;
          int best_n = 0, best_e = 0x7fffffff, best_v = 0;
          for (int n = -8; n <= 7; n++) {
            int v = av_clip_int16(n * (1 << shift) + pred);
            int e = v > x[j] ? v - x[j] : x[j] - v;
            if (e < best_e) {
              best_e = e;
              best_n = n;
              best_v = v;
            }
          }
          nb[j] = (uint8_t)(best_n & 0x0F);
          err += (int64_t)best_e * best_e;
          s2 = s1;
          s1 = best_v;
        }
        if (err < best_err) {
          best_err = err;
          best_h = (f << 4) | sf;
          memcpy(best_nib, nb, sizeof(nb));
          best_s1 = s1;
          best_s2 = s2;
        }
      }
    }
    memcpy(nib, best_nib, sizeof(best_nib));
    cs->sample1 = best_s1;
    cs->sample2 = best_s2;
    return best_h;
  }
};

/**
 * @brief EA (stereo only) encoder. Packet: le32 sample count, then four le16
 * state values (current and previous sample for left and right), then 36
 * pieces of 30 bytes, then a 0x0000 terminator. A piece holds two bytes with
 * the coefficient indices (left high, right low) and the shifts (20 minus the
 * nibble, left high, right low), followed by 28 bytes with the left nibble in
 * the high half and the right nibble in the low half. The state written to each
 * header is the encoder's running state, so the stream is continuous.
 */
class EncoderADPCM_EA : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1008;  // 36 pieces of 28 samples
  static const int PIECES = FRAME_SIZE / 28;

  EncoderADPCM_EA() {
    setCodecID(AV_CODEC_ID_ADPCM_EA);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() != 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = 4 + 8 + PIECES * 30 + 2;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);
    // count (le32), then the running state of both channels
    dst[0] = FRAME_SIZE & 0xFF;
    dst[1] = (FRAME_SIZE >> 8) & 0xFF;
    for (int ch = 0; ch < 2; ch++) {
      put16(dst + 4 + 4 * ch, s->status[ch].predictor);
      put16(dst + 6 + 4 * ch, s->status[ch].prev_sample);
    }

    uint8_t *piece = dst + 12;
    for (int p = 0; p < PIECES; p++, piece += 30) {
      int header[2];
      uint8_t nibs[2][28];
      for (int ch = 0; ch < 2; ch++) {
        int x[28];
        for (int k = 0; k < 28; k++) x[k] = samples[(p * 28 + k) * 2 + ch];
        header[ch] = encodeChannel(ch, x, nibs[ch]);
      }
      piece[0] = (uint8_t)(((header[0] >> 4) << 4) | (header[1] >> 4));
      // the decoder computes shift = 20 - nibble, so the nibble is the search
      // value sf itself
      piece[1] = (uint8_t)(((header[0] & 0x0F) << 4) | (header[1] & 0x0F));
      for (int k = 0; k < 28; k++) {
        piece[2 + k] = (uint8_t)(((nibs[0][k] & 0x0F) << 4) |
                                 (nibs[1][k] & 0x0F));
      }
    }
    // terminator stays zero from the memset
    return AV_OK;
  }
  static void put16(uint8_t *p, int v) {
    p[0] = v & 0xFF;
    p[1] = ((uint16_t)v >> 8) & 0xFF;
  }

  // Returns the coefficient index (high nibble) and shift nibble (low nibble)
  // as a header value in the form (index << 4) | shift_nibble; the caller
  // packs them. Nibbles are stored in nib; the running state is committed.
  int encodeChannel(int ch, const int *x, uint8_t *nib) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int64_t best_err = INT64_MAX;
    int best_h = 0;
    uint8_t best_nib[28];
    int best_cur = cs->predictor, best_prev = cs->prev_sample;

    for (int idx = 0; idx < 16; idx++) {
      for (int sf = 0; sf < 16; sf++) {
        const int c1 = ea_adpcm_table[idx];
        const int c2 = ea_adpcm_table[idx + 4];
        const int shift = 20 - sf;
        int cu = cs->predictor, pv = cs->prev_sample;
        int64_t err = 0;
        uint8_t nb[28];
        for (int k = 0; k < 28; k++) {
          int best_n = 0, best_e = 0x7fffffff, best_out = 0;
          for (int n = -8; n <= 7; n++) {
            int v = av_clip_int16(((n * (1 << shift)) + cu * c1 + pv * c2 + 0x80) >> 8);
            int e = v > x[k] ? v - x[k] : x[k] - v;
            if (e < best_e) {
              best_e = e;
              best_n = n;
              best_out = v;
            }
          }
          nb[k] = (uint8_t)(best_n & 0x0F);
          err += (int64_t)best_e * best_e;
          pv = cu;
          cu = best_out;
        }
        if (err < best_err) {
          best_err = err;
          best_h = (idx << 4) | sf;
          memcpy(best_nib, nb, sizeof(nb));
          best_cur = cu;
          best_prev = pv;
        }
      }
    }
    memcpy(nib, best_nib, sizeof(best_nib));
    cs->predictor = best_cur;
    cs->prev_sample = best_prev;
    return best_h;
  }
};

/**
 * @brief EA R1/R2/R3 encoder. Packet: a 4 byte sample count, one 4 byte offset
 * per channel (relative to the end of that table), then each channel's data in
 * 28 sample blocks of 15 bytes (a header byte with the coefficient index in the
 * high nibble and the shift in the low nibble, then 14 nibble bytes, high
 * nibble first). R1 starts every channel from a 4 byte state stored in the
 * data and does not keep state across packets. R2 and R3 keep the state in the
 * decoder across packets. R3 is big-endian throughout. The 0xEE escape (raw
 * samples) is never emitted; header 0xEE is skipped.
 */
class EncoderADPCM_EA_RX : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1008;  // 36 blocks of 28 samples
  static const int BLOCKS = FRAME_SIZE / 28;
  static const int BLOCK_BYTES = 15;

  EncoderADPCM_EA_RX(AVCodecID id) : variant_(id) {
    setCodecID(id);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = headerSize() + channels() * channelBytes();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);
    const bool be = variant_ == AV_CODEC_ID_ADPCM_EA_R3;
    put32(dst, FRAME_SIZE, be);

    int pos = headerSize();
    for (int ch = 0; ch < nch; ch++) {
      put32(dst + 4 + 4 * ch, pos - headerSize(), be);
      uint8_t *d = dst + pos;
      ADPCMChannelStatus *cs = &s->status[ch];
      int cur = 0, prev = 0;
      if (variant_ == AV_CODEC_ID_ADPCM_EA_R1) {
        d[0] = 0;
        d[1] = 0;
        d[2] = 0;
        d[3] = 0;
        d += 4;
      } else {
        cur = cs->predictor;
        prev = cs->prev_sample;
      }
      int x[28];
      for (int b = 0; b < BLOCKS; b++) {
        for (int k = 0; k < 28; k++) x[k] = samples[(b * 28 + k) * nch + ch];
        encodeBlock(x, &cur, &prev, d + b * BLOCK_BYTES);
      }
      if (variant_ != AV_CODEC_ID_ADPCM_EA_R1) {
        cs->predictor = cur;
        cs->prev_sample = prev;
      }
      pos += channelBytes();
    }
    return AV_OK;
  }
  AVCodecID variant_;

  int headerSize() { return 4 + 4 * channels(); }

  int channelBytes() {
    return BLOCKS * BLOCK_BYTES +
           (variant_ == AV_CODEC_ID_ADPCM_EA_R1 ? 4 : 0);
  }

  static void put32(uint8_t *p, uint32_t v, bool be) {
    for (int i = 0; i < 4; i++) {
      int shift = be ? (3 - i) * 8 : i * 8;
      p[i] = (v >> shift) & 0xFF;
    }
  }

  // mirrors DecoderADPCM_EA_RX: picks the header and nibbles for 28 samples
  void encodeBlock(const int *x, int *cur, int *prev, uint8_t *out) {
    int64_t best_err = INT64_MAX;
    int best_header = 0;
    uint8_t best_bytes[14];
    int best_cur = *cur, best_prev = *prev;

    for (int h = 0; h < 256; h++) {
      if (h == 0xEE) continue;
      const int c1 = ea_adpcm_table[h >> 4];
      const int c2 = ea_adpcm_table[(h >> 4) + 4];
      const int shift = 20 - (h & 0x0F);
      int cu = *cur, pv = *prev;
      int64_t err = 0;
      int nib[28];
      for (int k = 0; k < 28; k++) {
        int best_n = 0, best_e = 0x7fffffff, best_out = 0;
        for (int n = -8; n <= 7; n++) {
          int v = av_clip_int16(((n * (1 << shift)) + cu * c1 + pv * c2) >> 8);
          int e = v > x[k] ? v - x[k] : x[k] - v;
          if (e < best_e) {
            best_e = e;
            best_n = n;
            best_out = v;
          }
        }
        nib[k] = best_n;
        err += (int64_t)best_e * best_e;
        pv = cu;
        cu = best_out;
      }
      if (err < best_err) {
        best_err = err;
        best_header = h;
        for (int k = 0; k < 14; k++) {
          best_bytes[k] = (uint8_t)(((nib[2 * k] & 0x0F) << 4) |
                                    (nib[2 * k + 1] & 0x0F));
        }
        best_cur = cu;
        best_prev = pv;
      }
    }
    out[0] = (uint8_t)best_header;
    memcpy(out + 1, best_bytes, 14);
    *cur = best_cur;
    *prev = best_prev;
  }
};

/**
 * @brief EA XAS encoder. Each packet holds 128 samples per channel, one
 * 76 byte chunk per channel: four groups of two le16 header words (coefficient
 * index in the low nibble of the first word, shift = 20 - low nibble of the
 * second; the high bits of each word are the two raw samples of the group),
 * then 15 x 4 bytes of nibble pairs ordered by pair, then group. Groups are
 * independent, so each group searches all headers and nibbles.
 */
class EncoderADPCM_EA_XAS : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 128;  // samples per channel
  static const int GROUP = 32;
  static const int CHUNK = 76;

  EncoderADPCM_EA_XAS() {
    setCodecID(AV_CODEC_ID_ADPCM_EA_XAS);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = CHUNK * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);
    for (int ch = 0; ch < nch; ch++) {
      int x[FRAME_SIZE];
      for (int t = 0; t < FRAME_SIZE; t++) x[t] = samples[t * nch + ch];
      encodeChunk(x, dst + ch * CHUNK);
    }
    return AV_OK;
  }
  void encodeChunk(const int *x, uint8_t *out) {
    uint8_t data[4][15];
    for (int g = 0; g < 4; g++) {
      int w0, w1;
      encodeGroup(x + g * GROUP, &w0, &w1, data[g]);
      out[g * 4 + 0] = w0 & 0xFF;
      out[g * 4 + 1] = (w0 >> 8) & 0xFF;
      out[g * 4 + 2] = w1 & 0xFF;
      out[g * 4 + 3] = (w1 >> 8) & 0xFF;
    }
    uint8_t *d = out + 16;
    for (int k = 0; k < 15; k++) {
      for (int g = 0; g < 4; g++) d[k * 4 + g] = data[g][k];
    }
  }

  // mirrors DecoderADPCM_EA_XAS::decode_frame_impl for one group of 32 samples
  static void encodeGroup(const int *x, int *w0, int *w1, uint8_t *bytes) {
    const int raw0 = x[0] & ~0x0F;
    const int raw1 = x[1] & ~0x0F;
    int64_t best_err = INT64_MAX;
    int best_idx = 0, best_sf = 0;
    uint8_t best_bytes[15];

    for (int idx = 0; idx < 16; idx++) {
      for (int sf = 0; sf < 16; sf++) {
        const int c0 = ea_adpcm_table[idx];
        const int c1 = ea_adpcm_table[idx + 4];
        const int shift = 20 - sf;
        int h1 = raw0;  // s[-2]
        int h0 = raw1;  // s[-1]
        int64_t err = 0;
        uint8_t nb[15];
        for (int k = 0; k < 15; k++) {
          const int m = 2 + 2 * k;
          const int pred0 = h0 * c0 + h1 * c1 + 0x80;
          int n0 = 0, e0 = 0x7fffffff, out0 = 0;
          for (int n = -8; n <= 7; n++) {
            int v = av_clip_int16((n * (1 << shift) + pred0) >> 8);
            int e = v > x[m] ? v - x[m] : x[m] - v;
            if (e < e0) {
              e0 = e;
              n0 = n;
              out0 = v;
            }
          }
          const int pred1 = out0 * c0 + h0 * c1 + 0x80;
          int n1 = 0, e1 = 0x7fffffff, out1 = 0;
          for (int n = -8; n <= 7; n++) {
            int v = av_clip_int16((n * (1 << shift) + pred1) >> 8);
            int e = v > x[m + 1] ? v - x[m + 1] : x[m + 1] - v;
            if (e < e1) {
              e1 = e;
              n1 = n;
              out1 = v;
            }
          }
          err += (int64_t)e0 * e0 + (int64_t)e1 * e1;
          nb[k] = (uint8_t)(((n0 & 0x0F) << 4) | (n1 & 0x0F));
          h1 = out0;
          h0 = out1;
        }
        if (err < best_err) {
          best_err = err;
          best_idx = idx;
          best_sf = sf;
          memcpy(best_bytes, nb, sizeof(nb));
        }
      }
    }
    *w0 = (raw0 & 0xFFFF) | best_idx;
    *w1 = (raw1 & 0xFFFF) | best_sf;
    memcpy(bytes, best_bytes, sizeof(best_bytes));
  }
};

/**
 * @brief EA MAXIS XA encoder (mono or stereo). Each packet starts with one
 * header byte per channel: high nibble selects the coefficient pair, low nibble
 * gives shift = 20 - low nibble. The data follows as one byte per channel per
 * pair of samples (high nibble first). The sample history carries across
 * packets. Each channel searches all headers and keeps the one with the
 * smallest squared error over the packet.
 */
class EncoderADPCM_EA_MAXIS_XA : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_EA_MAXIS_XA() {
    setCodecID(AV_CODEC_ID_ADPCM_EA_MAXIS_XA);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (1 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    int nibbles[2][FRAME_SIZE];
    for (int ch = 0; ch < nch; ch++) {
      dst[ch] = (uint8_t)encodeChannel(ch, nibbles[ch]);
    }
    uint8_t *out = dst + nch;
    for (int k = 0; k < FRAME_SIZE / 2; k++) {
      for (int ch = 0; ch < nch; ch++) {
        *out++ = (uint8_t)(((nibbles[ch][2 * k] & 0x0F) << 4) |
                           (nibbles[ch][2 * k + 1] & 0x0F));
      }
    }
    return AV_OK;
  }
  // best header for one channel; stores its nibbles and commits the history
  int encodeChannel(int ch, int *nibbles) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int64_t best_err = INT64_MAX;
    int best_header = 0;
    int best_nib[FRAME_SIZE];
    int best_s1 = cs->sample1, best_s2 = cs->sample2;

    for (int header = 0; header < 256; header++) {
      int c0 = ea_adpcm_table[(header >> 4)];
      int c1 = ea_adpcm_table[(header >> 4) + 4];
      int shift = 20 - (header & 0x0F);
      int s1 = cs->sample1, s2 = cs->sample2;
      int64_t err = 0;
      int nib[FRAME_SIZE];
      for (int t = 0; t < FRAME_SIZE; t++) {
        int target = samples[t * channels() + ch];
        int best_n = 0, best_e = 0x7fffffff, best_out = 0;
        for (int n = -8; n <= 7; n++) {
          int level = n * (1 << shift);
          int out = av_clip_int16((level + s1 * c0 + s2 * c1 + 0x80) >> 8);
          int e = out > target ? out - target : target - out;
          if (e < best_e) {
            best_e = e;
            best_n = n;
            best_out = out;
          }
        }
        nib[t] = best_n;
        err += (int64_t)best_e * best_e;
        s2 = s1;
        s1 = best_out;
      }
      if (err < best_err) {
        best_err = err;
        best_header = header;
        memcpy(best_nib, nib, sizeof(nib));
        best_s1 = s1;
        best_s2 = s2;
      }
    }
    memcpy(nibbles, best_nib, sizeof(best_nib));
    cs->sample1 = best_s1;
    cs->sample2 = best_s2;
    return best_header;
  }
};

/**
 * @brief 4XM ADPCM encoder. Header: le16 predictor per channel, then le16 step
 * index per channel. Each channel then has FRAME_SIZE/2 bytes of nibbles (low
 * nibble first), planar. The reconstruction uses a shift of 4 (see
 * DecoderADPCM_4XM).
 */
class EncoderADPCM_4XM : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_4XM() {
    setCodecID(AV_CODEC_ID_ADPCM_4XM);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      dst[ch * 2] = first & 0xFF;
      dst[ch * 2 + 1] = ((uint16_t)first >> 8) & 0xFF;
      // steps are already zero
    }

    uint8_t *out = dst + 4 * nch;
    for (int ch = 0; ch < nch; ch++) {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t lo = quantize(ch, samples[t * nch + ch]);
        uint8_t hi = quantize(ch, samples[(t + 1) * nch + ch]);
        *out++ = lo | (hi << 4);
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 4);
  }
};

/**
 * @brief IMA EACS encoder. Header: le32 sample count, then per channel an le32
 * step index followed by an le32 predictor (both groups channel-ordered). The
 * header resets the decoder for every packet. Stereo packs the left sample in
 * the high nibble; mono packs the first sample in the high nibble.
 */
class EncoderADPCM_IMA_EACS : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_EACS() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_EA_EACS);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = 4 + 8 * channels() + (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    const int hdr = 4 + 8 * nch;
    memset(dst, 0, avctx.block_align);

    // sample count, step indices (0) and predictors (first sample)
    dst[0] = FRAME_SIZE & 0xFF;
    dst[1] = (FRAME_SIZE >> 8) & 0xFF;
    dst[2] = 0;
    dst[3] = 0;
    for (int ch = 0; ch < nch; ch++) {
      int32_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      uint8_t *pred = dst + 4 + 4 * nch + 4 * ch;  // predictors follow steps
      pred[0] = first & 0xFF;
      pred[1] = (first >> 8) & 0xFF;
      pred[2] = (first < 0) ? 0xFF : 0;
      pred[3] = (first < 0) ? 0xFF : 0;
    }

    uint8_t *out = dst + hdr;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA APC encoder. No per-packet header: the decoder keeps its state
 * across packets (starting from zero without extradata), so the encoder does
 * the same. Stereo packs the left sample in the high nibble; mono packs the
 * first sample in the high nibble.
 */
class EncoderADPCM_IMA_APC : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_APC() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_APC);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA SMJPEG encoder. Header per channel: be16 predictor, step index
 * byte, one unused byte. Nibbles use the QuickTime reconstruction (see
 * DecoderADPCM_IMA_SMJPEG). Stereo packs the left sample in the high nibble;
 * mono packs the first sample in the high nibble.
 */
class EncoderADPCM_IMA_SMJPEG : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_SMJPEG() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_SMJPEG);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      dst[ch * 4 + 0] = (first >> 8) & 0xFF;  // predictor (be16)
      dst[ch * 4 + 1] = first & 0xFF;
      dst[ch * 4 + 2] = 0;                    // step index
      dst[ch * 4 + 3] = 0;                    // unused
    }

    uint8_t *out = dst + 4 * nch;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  // evaluates every nibble with the decoder's QT reconstruction and keeps the
  // closest one, then advances the state exactly as the decoder does
  uint8_t quantize(int ch, int16_t sample) {
    ADPCMChannelStatus *cs = &s->status[ch];
    int step = ff_adpcm_step_table[cs->step_index];
    int best = 0, best_pred = 0, best_e = 0x7fffffff;
    for (int nibble = 0; nibble < 16; nibble++) {
      int diff = step >> 3;
      if (nibble & 4) diff += step;
      if (nibble & 2) diff += step >> 1;
      if (nibble & 1) diff += step >> 2;
      int pred = av_clip_int16((nibble & 8) ? cs->predictor - diff
                                            : cs->predictor + diff);
      int e = pred > sample ? pred - sample : sample - pred;
      if (e < best_e) {
        best_e = e;
        best = nibble;
        best_pred = pred;
      }
    }
    cs->predictor = best_pred;
    cs->step_index =
        av_clip(cs->step_index + ff_adpcm_index_table[best], 0, 88);
    return (uint8_t)best;
  }
};

/**
 * @brief IMA MOFLEX encoder. Header per channel (le16 step index, le16
 * predictor) resets the decoder for each packet. Samples are then coded in
 * 256 sample subframes; within a subframe each channel has 128 bytes, low
 * nibble first. The state carries across subframes.
 */
class EncoderADPCM_IMA_MOFLEX : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel
  static const int SUBFRAME = 256;

  EncoderADPCM_IMA_MOFLEX() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_MOFLEX);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      // header: step index (le16) then predictor (le16)
      dst[ch * 4 + 0] = 0;
      dst[ch * 4 + 1] = 0;
      dst[ch * 4 + 2] = first & 0xFF;
      dst[ch * 4 + 3] = (first >> 8) & 0xFF;
    }

    uint8_t *out = dst + 4 * nch;
    for (int sub = 0; sub < FRAME_SIZE / SUBFRAME; sub++) {
      for (int ch = 0; ch < nch; ch++) {
        for (int n = 0; n < SUBFRAME; n += 2) {
          int t = sub * SUBFRAME + n;
          uint8_t lo = quantize(ch, samples[t * nch + ch]);
          uint8_t hi = quantize(ch, samples[(t + 1) * nch + ch]);
          *out++ = lo | (hi << 4);
        }
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA RAD encoder. Header per channel (le16 step index, le16
 * predictor). Each byte holds the low nibble (earlier sample) and the high
 * nibble (later sample) of one channel; stereo emits one byte per channel for
 * each pair of samples.
 */
class EncoderADPCM_IMA_RAD : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_RAD() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_RAD);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = channels() * (4 + FRAME_SIZE / 2);
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    memset(dst, 0, avctx.block_align);

    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      dst[ch * 4 + 0] = 0;
      dst[ch * 4 + 1] = 0;
      dst[ch * 4 + 2] = first & 0xFF;
      dst[ch * 4 + 3] = (first >> 8) & 0xFF;
    }

    uint8_t *out = dst + 4 * nch;
    for (int n = 0; n < FRAME_SIZE; n += 2) {
      for (int ch = 0; ch < nch; ch++) {
        uint8_t lo = quantize(ch, samples[n * nch + ch]);
        uint8_t hi = quantize(ch, samples[(n + 1) * nch + ch]);
        *out++ = lo | (hi << 4);
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA ISS encoder. Each packet starts with a 4 byte header per channel
 * (le16 predictor, le16 step index) that resets the decoder, followed by
 * standard IMA nibbles. Stereo puts the left sample in the high nibble; mono
 * puts the first sample in the low nibble.
 */
class EncoderADPCM_IMA_ISS : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_IMA_ISS() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_ISS);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = 4 * channels() + (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *nib = dst + 4 * nch;
    memset(dst, 0, avctx.block_align);

    // header: every packet restarts from the first sample of each channel
    for (int ch = 0; ch < nch; ch++) {
      int16_t first = samples[ch];
      s->status[ch].predictor = first;
      s->status[ch].step_index = 0;
      dst[ch * 4 + 0] = first & 0xFF;
      dst[ch * 4 + 1] = (first >> 8) & 0xFF;
      dst[ch * 4 + 2] = 0;
      dst[ch * 4 + 3] = 0;
    }

    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        nib[t] = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t first = quantize(0, samples[t]);
        uint8_t second = quantize(0, samples[t + 1]);
        nib[t / 2] = first | (second << 4);
      }
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int16_t sample) {
    return adpcm_ima_quantize(&s->status[ch], sample, 3);
  }
};

/**
 * @brief IMA DK3 encoder (stereo only). The 16 byte block header holds 10
 * unused bytes, the sum and diff predictors (le16) and their step indices.
 * Each pair of stereo frames consumes three nibbles in the order sum, diff,
 * sum, packed low nibble first. The diff value is the mean of both frames.
 */
class EncoderADPCM_IMA_DK3 : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel
  static const int HEADER_SIZE = 16;

  EncoderADPCM_IMA_DK3() {
    setCodecID(AV_CODEC_ID_ADPCM_IMA_DK3);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    // the decoder works on a sum/diff pair, so only stereo is supported
    if (channels() != 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = HEADER_SIZE + FRAME_SIZE * 3 / 4;
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    uint8_t *nib = dst + HEADER_SIZE;
    memset(dst, 0, avctx.block_align);

    // each frame restarts from the header, so reset the state from the
    // first stereo pair
    int sum0 = (samples[0] + samples[1]) >> 1;
    int diff0 = (samples[0] - samples[1]) >> 1;
    s->status[0].predictor = sum0;
    s->status[1].predictor = diff0;
    s->status[0].step_index = 0;
    s->status[1].step_index = 0;

    // header: 10 unused bytes, predictors and step indices
    out = dst + 10;
    ByteWriter(out).putLe16(sum0);
    ByteWriter(out).putLe16(diff0);
    *out++ = 0;
    *out++ = 0;

    int nidx = 0;
    auto put = [&](int nibble) {
      if (nidx & 1) {
        nib[nidx >> 1] |= nibble << 4;
      } else {
        nib[nidx >> 1] = nibble;
      }
      nidx++;
    };

    for (int t = 0; t < FRAME_SIZE; t += 2) {
      const int16_t *f0 = samples + t * 2;
      const int16_t *f1 = f0 + 2;
      int sum_a = (f0[0] + f0[1]) >> 1;
      int sum_c = (f1[0] + f1[1]) >> 1;
      int diff = ((f0[0] - f0[1]) + (f1[0] - f1[1])) >> 2;
      put(quantize(0, sum_a));
      put(quantize(1, diff));
      put(quantize(0, sum_c));
    }
    return AV_OK;
  }
  uint8_t quantize(int ch, int target) {
    return adpcm_ima_quantize(&s->status[ch], target, 3);
  }
};

/**
 * @brief Creative (CT) 4-bit ADPCM encoder. Two nibbles per byte; mono packs
 * two consecutive samples (high nibble first), stereo packs one sample per
 * channel (left in the high nibble). The predictor and step carry over
 * between blocks. Each nibble is chosen by evaluating all 16 codes with the
 * exact update rule of DecoderADPCM_CT::adpcm_ct_expand_nibble.
 */
class EncoderADPCM_CT : public ADPCMEncoder {
 public:
  static const int FRAME_SIZE = 1024;  // samples per channel

  EncoderADPCM_CT() {
    setCodecID(AV_CODEC_ID_ADPCM_CT);
    sample_formats.push_back(AV_SAMPLE_FMT_S16);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 2) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    s->status[0].step = s->status[1].step = 511;
    avctx.frame_size = FRAME_SIZE;
    avctx.block_align = (FRAME_SIZE / 2) * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    const int nch = channels();
    if (frame->nb_samples != FRAME_SIZE) return AVERROR(AVERROR_INVALID);
    uint8_t *out = dst;
    if (nch == 2) {
      for (int t = 0; t < FRAME_SIZE; t++) {
        uint8_t left = quantize(0, samples[t * 2]);
        uint8_t right = quantize(1, samples[t * 2 + 1]);
        *out++ = (left << 4) | right;
      }
    } else {
      for (int t = 0; t < FRAME_SIZE; t += 2) {
        uint8_t hi = quantize(0, samples[t]);
        uint8_t lo = quantize(0, samples[t + 1]);
        *out++ = (hi << 4) | lo;
      }
    }
    return AV_OK;
  }
  // evaluates the decoder's update for every nibble, picks the one whose
  // reconstructed value is closest to the input, then advances the state
  uint8_t quantize(int ch, int16_t sample) {
    ADPCMChannelStatus *cs = &c->status[ch];
    int best = 0, best_pred = 0;
    int best_e = 0x7fffffff;
    for (int nibble = 0; nibble < 16; nibble++) {
      int diff = ((2 * (nibble & 7) + 1) * cs->step) >> 3;
      int pred = ((cs->predictor * 254) >> 8) + (nibble & 8 ? -diff : diff);
      pred = av_clip_int16(pred);
      int e = pred > sample ? pred - sample : sample - pred;
      if (e < best_e) {
        best_e = e;
        best = nibble;
        best_pred = pred;
      }
    }
    int new_step = (ff_adpcm_AdaptationTable[best & 7] * cs->step) >> 8;
    cs->predictor = best_pred;
    cs->step = av_clip(new_step, 511, 32767);
    return (uint8_t)best;
  }
};

/**
 * @brief GameCube AFC ADPCM encoder. Each channel holds one 9 byte subframe
 * per 16 samples: a scale/coefficient-index byte followed by 16 nibbles (high
 * nibble first). The coefficient index and scale are chosen per subframe.
 */
class EncoderADPCM_AFC : public ADPCMEncoder {
 public:
  static const int SUBFRAME_SAMPLES = 16;

  EncoderADPCM_AFC() {
    setCodecID(AV_CODEC_ID_ADPCM_AFC);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = SUBFRAME_SAMPLES;
    avctx.block_align = 9 * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != SUBFRAME_SAMPLES) return AVERROR(AVERROR_INVALID);
    // channel-major layout: each channel's subframe is contiguous
    for (int ch = 0; ch < channels(); ch++) {
      encodeSubframe(&c->status[ch], samples_p[ch], dst + ch * 9);
    }
    return AV_OK;
  }
  void encodeSubframe(ADPCMChannelStatus *cs, const int16_t *in, uint8_t *out) {
    int index = 0, exp = 0;
    encodeDSPSubframe(cs, in, SUBFRAME_SAMPLES, afc_coeffs[0], afc_coeffs[1],
                      16, out + 1, index, exp);
    out[0] = (uint8_t)((exp << 4) | index);
  }
};

/**
 * @brief GameCube THP ADPCM encoder (big and little endian variants). A
 * packet holds an 8 byte header (unused channel size and coded sample count),
 * a coefficient table of 16 values per channel, 4 bytes of initial state per
 * channel, and then 8 byte subframes of 14 samples for each channel.
 */
class EncoderADPCM_THP : public ADPCMEncoder {
 public:
  static const int SUBFRAMES = 32;  // per channel and packet
  static const int FRAME_SAMPLES = 14 * SUBFRAMES;

  EncoderADPCM_THP(AVCodecID id) {
    setCodecID(id);
    sample_formats.push_back(AV_SAMPLE_FMT_S16P);
  }



 protected:

  int adpcm_encode_init_impl() {
    if (channels() < 1 || channels() > 6) return AVERROR(AVERROR_INVALID);
    memset(&s->status, 0, sizeof(s->status));
    avctx.frame_size = FRAME_SAMPLES;
    avctx.block_align = 8 + 36 * channels() + 8 * SUBFRAMES * channels();
    return AV_OK;
  }

  int adpcm_encode_frame_impl(AVPacket *avpkt, const AVFrame *frame,
                              int *got_packet_ptr) {
    if (frame->nb_samples != FRAME_SAMPLES) return AVERROR(AVERROR_INVALID);
    const int nch = channels();
    uint8_t *out = dst;

    // header: 4 bytes of unused channel size, then the coded sample count
    put32(out, 0);
    put32(out + 4, FRAME_SAMPLES);
    out += 8;

    // coefficient table: 8 coefficient pairs per channel, 16 values
    for (int ch = 0; ch < nch; ch++) {
      for (int i = 0; i < 8; i++) {
        put16(out, afc_coeffs[0][i]);
        put16(out + 2, afc_coeffs[1][i]);
        out += 4;
      }
    }

    // initial state per channel (only read by the first packet)
    for (int ch = 0; ch < nch; ch++) {
      put16(out, c->status[ch].sample1);
      put16(out + 2, c->status[ch].sample2);
      out += 4;
    }

    // subframes, channel by channel
    for (int ch = 0; ch < nch; ch++) {
      for (int k = 0; k < SUBFRAMES; k++) {
        int index = 0, exp = 0;
        encodeDSPSubframe(&c->status[ch], samples_p[ch] + k * 14, 14,
                          afc_coeffs[0], afc_coeffs[1], 8, out + 1, index,
                          exp);
        out[0] = (uint8_t)((index << 4) | exp);
        out += 8;
      }
    }
    return AV_OK;
  }
  bool isLE() { return codecID() == AV_CODEC_ID_ADPCM_THP_LE; }

  void put16(uint8_t *p, int v) {
    if (isLE()) {
      p[0] = v & 0xFF;
      p[1] = (v >> 8) & 0xFF;
    } else {
      p[0] = (v >> 8) & 0xFF;
      p[1] = v & 0xFF;
    }
  }

  void put32(uint8_t *p, uint32_t v) {
    if (isLE()) {
      for (int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF;
    } else {
      for (int i = 0; i < 4; i++) p[i] = (v >> (24 - 8 * i)) & 0xFF;
    }
  }
};

class ADPCMEncoderFactory {
 public:
  static ADPCMEncoder *create(AVCodecID id) {
    switch (id) {
      case AV_CODEC_ID_ADPCM_IMA_WAV:
        return new EncoderADPCM_IMA_WAV();
      case AV_CODEC_ID_ADPCM_IMA_QT:
        return new EncoderADPCM_IMA_QT();
      case AV_CODEC_ID_ADPCM_IMA_SSI:
        return new EncoderADPCM_IMA_SSI();
      case AV_CODEC_ID_ADPCM_IMA_ALP:
        return new EncoderADPCM_IMA_ALP();
      case AV_CODEC_ID_ADPCM_MS:
        return new EncoderADPCM_MS();
      case AV_CODEC_ID_ADPCM_SWF:
        return new EncoderADPCM_SWF();
      case AV_CODEC_ID_ADPCM_YAMAHA:
        return new EncoderADPCM_YAMAHA();
      case AV_CODEC_ID_ADPCM_IMA_APM:
        return new EncoderADPCM_IMA_APM();
      case AV_CODEC_ID_ADPCM_IMA_AMV:
        return new EncoderADPCM_IMA_AMV();
      case AV_CODEC_ID_ADPCM_ARGO:
        return new EncoderADPCM_ARGO();
      case AV_CODEC_ID_ADPCM_IMA_WS:
        return new EncoderADPCM_IMA_WS();
      case AV_CODEC_ID_ADPCM_PSX:
        return new EncoderADPCM_PSX();
      case AV_CODEC_ID_ADPCM_IMA_DK4:
        return new EncoderADPCM_IMA_DK4();
      case AV_CODEC_ID_ADPCM_AICA:
        return new EncoderADPCM_AICA();
      case AV_CODEC_ID_ADPCM_IMA_OKI:
        return new EncoderADPCM_IMA_OKI();
      case AV_CODEC_ID_ADPCM_AFC:
        return new EncoderADPCM_AFC();
      case AV_CODEC_ID_ADPCM_THP:
        return new EncoderADPCM_THP(AV_CODEC_ID_ADPCM_THP);
      case AV_CODEC_ID_ADPCM_THP_LE:
        return new EncoderADPCM_THP(AV_CODEC_ID_ADPCM_THP_LE);
      case AV_CODEC_ID_ADPCM_CT:
        return new EncoderADPCM_CT();
      case AV_CODEC_ID_ADPCM_IMA_DK3:
        return new EncoderADPCM_IMA_DK3();
      case AV_CODEC_ID_ADPCM_IMA_EA_SEAD:
        return new EncoderADPCM_IMA_EA_SEAD();
      case AV_CODEC_ID_ADPCM_IMA_ISS:
        return new EncoderADPCM_IMA_ISS();
      case AV_CODEC_ID_ADPCM_IMA_ACORN:
        return new EncoderADPCM_IMA_ACORN();
      case AV_CODEC_ID_ADPCM_IMA_DAT4:
        return new EncoderADPCM_IMA_DAT4();
      case AV_CODEC_ID_ADPCM_IMA_MOFLEX:
        return new EncoderADPCM_IMA_MOFLEX();
      case AV_CODEC_ID_ADPCM_IMA_RAD:
        return new EncoderADPCM_IMA_RAD();
      case AV_CODEC_ID_ADPCM_IMA_SMJPEG:
        return new EncoderADPCM_IMA_SMJPEG();
      case AV_CODEC_ID_ADPCM_IMA_APC:
        return new EncoderADPCM_IMA_APC();
      case AV_CODEC_ID_ADPCM_IMA_EA_EACS:
        return new EncoderADPCM_IMA_EACS();
      case AV_CODEC_ID_ADPCM_ZORK:
        return new EncoderADPCM_ZORK();
      case AV_CODEC_ID_ADPCM_XMD:
        return new EncoderADPCM_XMD();
      case AV_CODEC_ID_ADPCM_AGM:
        return new EncoderADPCM_AGM();
      case AV_CODEC_ID_ADPCM_MTAF:
        return new EncoderADPCM_MTAF();
      case AV_CODEC_ID_ADPCM_DTK:
        return new EncoderADPCM_DTK();
      case AV_CODEC_ID_ADPCM_4XM:
        return new EncoderADPCM_4XM();
      case AV_CODEC_ID_ADPCM_EA_MAXIS_XA:
        return new EncoderADPCM_EA_MAXIS_XA();
      case AV_CODEC_ID_ADPCM_EA_XAS:
        return new EncoderADPCM_EA_XAS();
      case AV_CODEC_ID_ADPCM_EA_R1:
        return new EncoderADPCM_EA_RX(AV_CODEC_ID_ADPCM_EA_R1);
      case AV_CODEC_ID_ADPCM_EA_R2:
        return new EncoderADPCM_EA_RX(AV_CODEC_ID_ADPCM_EA_R2);
      case AV_CODEC_ID_ADPCM_EA_R3:
        return new EncoderADPCM_EA_RX(AV_CODEC_ID_ADPCM_EA_R3);
      case AV_CODEC_ID_ADPCM_EA:
        return new EncoderADPCM_EA();
      case AV_CODEC_ID_ADPCM_XA:
        return new EncoderADPCM_XA();
      case AV_CODEC_ID_ADPCM_IMA_CUNNING:
        return new EncoderADPCM_IMA_CUNNING();
      case AV_CODEC_ID_ADPCM_IMA_MTF:
        return new EncoderADPCM_IMA_MTF();
      case AV_CODEC_ID_ADPCM_SBPRO_2:
      case AV_CODEC_ID_ADPCM_SBPRO_3:
      case AV_CODEC_ID_ADPCM_SBPRO_4:
        return new EncoderADPCM_SBPRO_X(id);

      default:
        av_log(avctx, AV_LOG_ERROR, "ERROR: encoder [%d] not implemented\n", id);
        return nullptr;
    };
  }
};

}  // namespace adpcm_ffmpeg