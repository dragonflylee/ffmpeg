/* SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 Souldbminer
 * Drako3d hardware decoder for Nintendo Switch 2
 */

#include "avcodec.h"
#include "codec_internal.h"
#include "decode.h"
#include "packet.h"
#include "libavutil/log.h"
#include "libavutil/mem.h"
#include "viddec.h"

#ifdef __SWITCH2__
#include <switch2/video/decoder.h>
#define VIDDEC_CODEC_ID 4 /* ViddecCodec_Vp8 */
#endif

typedef struct {
    ViddecBackend be;
    AVPacket *pending; /* Unsubmitted packet kept across EAGAIN. */
    int inited;
} ViddecVp8Context;

static int viddec_vp8_init(AVCodecContext *avctx)
{
    ViddecVp8Context *ctx = avctx->priv_data;
    memset(&ctx->be, 0, sizeof(ctx->be));
    ctx->pending = NULL;
    ctx->inited = 0;
    avctx->pix_fmt = AV_PIX_FMT_NV12;
    avctx->has_b_frames = 0;
#ifdef __SWITCH2__
    /* Same early-create rationale as VP9. */
    if (avctx->coded_width > 0 && avctx->coded_height > 0) {
        int ret = viddec_create(&ctx->be, avctx, VIDDEC_CODEC_ID, 0, NULL, 0);
        if (ret < 0)
            return ret;
        ctx->inited = 1;
    }
#endif
    return 0;
}

static int viddec_vp8_receive_frame(AVCodecContext *avctx, AVFrame *frame)
{
    ViddecVp8Context *ctx = avctx->priv_data;
    int ret;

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
                ret = viddec_create(&ctx->be, avctx, VIDDEC_CODEC_ID, 0, NULL, 0);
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

static void viddec_vp8_flush(AVCodecContext *avctx)
{
    ViddecVp8Context *ctx = avctx->priv_data;
    av_packet_free(&ctx->pending);
    ctx->pending = NULL;
    viddec_flush(&ctx->be);
}

static int viddec_vp8_close(AVCodecContext *avctx)
{
    ViddecVp8Context *ctx = avctx->priv_data;
    av_packet_free(&ctx->pending);
    ctx->pending = NULL;
    viddec_close(&ctx->be);
    return 0;
}

const FFCodec ff_vp8_viddec_decoder = {
    .p.name = "vp8_viddec",
    CODEC_LONG_NAME("VP8 NVIDIA T239 NVDEC"),
    .p.type = AVMEDIA_TYPE_VIDEO,
    .p.id = AV_CODEC_ID_VP8,
    .priv_data_size = sizeof(ViddecVp8Context),
    FF_CODEC_RECEIVE_FRAME_CB(viddec_vp8_receive_frame),
    .p.capabilities = AV_CODEC_CAP_DELAY | AV_CODEC_CAP_AVOID_PROBING | AV_CODEC_CAP_HARDWARE,
    .caps_internal = FF_CODEC_CAP_SETS_FRAME_PROPS | FF_CODEC_CAP_NOT_INIT_THREADSAFE,
    .hw_configs = viddec_hw_configs,
    .p.wrapper_name = "viddec",
    .flush = viddec_vp8_flush,
    .close = viddec_vp8_close,
    .init = viddec_vp8_init,
};
