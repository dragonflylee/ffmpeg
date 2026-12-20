/* SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 Souldbminer
 * Drako3d hardware decoder for Nintendo Switch 2
 */

#include <string.h>

#include "avcodec.h"
#include "codec_internal.h"
#include "decode.h"
#include "packet.h"
#include "cbs.h"
#include "cbs_av1.h"
#include "libavutil/log.h"
#include "libavutil/mem.h"
#include "viddec.h"

#ifdef __SWITCH2__
#include <switch2/video/decoder.h>
#define VIDDEC_CODEC_ID 3 /* ViddecCodec_Av1 */
#endif

typedef struct {
    ViddecBackend be;
    AVPacket *pending; /* Unsubmitted packet kept across EAGAIN. */
    int inited;
} ViddecAv1Context;

static int viddec_av1_bit_depth(AVCodecContext *avctx)
{
    CodedBitstreamContext *cbc;
    CodedBitstreamFragment frag = { 0 };
    const CodedBitstreamAV1Context *av1;
    int ret, depth = 8;

    if (!avctx->extradata_size)
        return 8;

    ret = ff_cbs_init(&cbc, AV_CODEC_ID_AV1, avctx);
    if (ret < 0)
        return 8;

    ret = ff_cbs_read_extradata_from_codec(cbc, &frag, avctx);
    av1 = cbc->priv_data;
    if (ret >= 0 && av1->sequence_header)
        depth = av1->bit_depth;

    ff_cbs_fragment_reset(&frag);
    ff_cbs_close(&cbc);
    return depth;
}

static int viddec_av1_init(AVCodecContext *avctx)
{
    ViddecAv1Context *ctx = avctx->priv_data;
    memset(&ctx->be, 0, sizeof(ctx->be));
    ctx->pending = NULL;
    ctx->inited = 0;
    if (viddec_av1_bit_depth(avctx) > 8)
        return AVERROR(ENOSYS);
    avctx->pix_fmt = AV_PIX_FMT_NV12;
    avctx->has_b_frames = 2;
#ifdef __SWITCH2__
    /* Same early-create rationale as VP9. AV1 requires block-linear
     * output and the "video/av1" config string, both passed exactly as
     * the lazy first-packet create would. */
    if (avctx->coded_width > 0 && avctx->coded_height > 0) {
        static const char mime[] = "video/av1";
        int ret = viddec_create(&ctx->be, avctx, VIDDEC_CODEC_ID, 1,
                                mime, strlen(mime));
        if (ret < 0)
            return ret;
        ctx->inited = 1;
    }
#endif
    return 0;
}

static int viddec_av1_receive_frame(AVCodecContext *avctx, AVFrame *frame)
{
    ViddecAv1Context *ctx = avctx->priv_data;
    int ret;

    /* Single pipeline to avoid blockage: drain first. */
    ret = viddec_poll(&ctx->be, avctx);
    if (ret < 0)
        return ret;

    if (ctx->be.eos_pending && !ctx->be.eos_done) {
        ret = viddec_submit(&ctx->be, NULL, 0, 0,
                            AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0, 1);
        if (ret < 0 && ret != AVERROR(EAGAIN))
            return ret;
    }

    if (!ctx->pending && !ctx->be.eos_sent && !ctx->be.eos_pending) {
        AVPacket pkt = { 0 };
        ret = ff_decode_get_packet(avctx, &pkt);
        if (ret == AVERROR_EOF) {
            if (ctx->inited && !ctx->be.eos_sent) {
                ret = viddec_submit(&ctx->be, NULL, 0, 0,
                                    AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0, 1);
                if (ret < 0 && ret != AVERROR(EAGAIN))
                    return ret;
            }
            if (!ctx->inited || viddec_drained(&ctx->be))
                return AVERROR_EOF;
        } else if (ret < 0) {
            return ret;
        } else if (!pkt.size) {
            av_packet_unref(&pkt);
        } else {
            if (!ctx->inited) {
#ifdef __SWITCH2__
                static const char mime[] = "video/av1";
                ret = viddec_create(&ctx->be, avctx, VIDDEC_CODEC_ID, 1,
                                    mime, strlen(mime));
                if (ret < 0) {
                    av_packet_unref(&pkt);
                    return ret;
                }
#else
                av_packet_unref(&pkt);
                return AVERROR(ENOSYS);
#endif
                ctx->inited = 1;
            }
            ctx->pending = av_packet_alloc();
            if (!ctx->pending) {
                av_packet_unref(&pkt);
                return AVERROR(ENOMEM);
            }
            av_packet_move_ref(ctx->pending, &pkt);
        }
    }

    if (ctx->pending) {
        AVPacket *pkt = ctx->pending;
        int64_t pts = pkt->pts;
        int64_t dts = pkt->dts;
        int64_t eff = (pts != AV_NOPTS_VALUE) ? pts
                      : (dts != AV_NOPTS_VALUE) ? dts : 0;
        ret = viddec_submit(&ctx->be, pkt->data, pkt->size,
                            viddec_pts_to_ns(avctx, eff),
                            pts, dts,
                            !!(pkt->flags & AV_PKT_FLAG_KEY), 0);
        if (ret < 0 && ret != AVERROR(EAGAIN))
            return ret;
        if (!ret) {
            av_packet_free(&ctx->pending);
            ctx->pending = NULL;
        }
    }

    if (viddec_emit_one(&ctx->be, frame))
        return 0;
    if (viddec_drained(&ctx->be))
        return AVERROR_EOF;
    return AVERROR(EAGAIN);
}

static void viddec_av1_flush(AVCodecContext *avctx)
{
    ViddecAv1Context *ctx = avctx->priv_data;
    av_packet_free(&ctx->pending);
    ctx->pending = NULL;
    viddec_flush(&ctx->be);
}

static int viddec_av1_close(AVCodecContext *avctx)
{
    ViddecAv1Context *ctx = avctx->priv_data;
    av_packet_free(&ctx->pending);
    ctx->pending = NULL;
    viddec_close(&ctx->be);
    return 0;
}

const FFCodec ff_av1_viddec_decoder = {
    .p.name = "av1_viddec",
    CODEC_LONG_NAME("AV1 NVIDIA T239 NVDEC"),
    .p.type = AVMEDIA_TYPE_VIDEO,
    .p.id = AV_CODEC_ID_AV1,
    .priv_data_size = sizeof(ViddecAv1Context),
    FF_CODEC_RECEIVE_FRAME_CB(viddec_av1_receive_frame),
    .p.capabilities = AV_CODEC_CAP_DELAY | AV_CODEC_CAP_AVOID_PROBING | AV_CODEC_CAP_HARDWARE,
    .caps_internal = FF_CODEC_CAP_SETS_FRAME_PROPS | FF_CODEC_CAP_NOT_INIT_THREADSAFE,
    .hw_configs = viddec_hw_configs,
    .p.wrapper_name = "viddec",
    .flush = viddec_av1_flush,
    .close = viddec_av1_close,
    .init = viddec_av1_init,
};
