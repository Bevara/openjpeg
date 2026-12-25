/*
*			GPAC - Multimedia Framework C SDK
*
 *			Authors: Jean Le Feuvre
 *			Copyright (c) Telecom ParisTech 2000-2024
*					All rights reserved
*
*  This file is part of GPAC / openjpeg2k decoder filter
*
*  GPAC is free software; you can redistribute it and/or modify
*  it under the terms of the GNU Lesser General Public License as published by
*  the Free Software Foundation; either version 2, or (at your option)
*  any later version.
*
*  GPAC is distributed in the hope that it will be useful,
*  but WITHOUT ANY WARRANTY; without even the implied warranty of
*  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
*  GNU Lesser General Public License for more details.
*
*  You should have received a copy of the GNU Lesser General Public
*  License along with this library; see the file COPYING.  If not, write to
*  the Free Software Foundation, 675 Mass Ave, Cambridge, MA 02139, USA.
*
*/

#include <gpac/filters.h>

#ifdef GPAC_HAS_JP2

//we MUST set OPJ_STATIC before including openjpeg.h
#if !defined(__GNUC__) && (defined(_WIN32_WCE) || defined (WIN32))
#  define OPJ_STATIC
#endif

#include <gpac/constants.h>
#include <gpac/bitstream.h>
#include <gpac/isomedia.h>

#include <openjpeg.h>
#include <math.h>

#ifdef OPJ_PROFILE_NONE
#define OPENJP2	1

# if !defined(__GNUC__) && (defined(_WIN32_WCE) || defined (WIN32))
#  if defined(_DEBUG)
#   pragma comment(lib, "libopenjp2d")
#  else
#   pragma comment(lib, "libopenjp2")
#  endif
# endif

#else

#define OPENJP2	0

# if !defined(__GNUC__) && (defined(_WIN32_WCE) || defined (WIN32))
#  if defined(_DEBUG)
#   pragma comment(lib, "LibOpenJPEGd")
#  else
#   pragma comment(lib, "LibOpenJPEG")
#  endif
# endif

#endif

typedef struct
{
	GF_FilterPid *ipid, *opid;
	u32 cfg_crc;
	/*no support for scalability with JPEG (progressive JPEG to test)*/
	u32 bpp, nb_comp, width, height, out_size, pixel_format, dsi_size;
	/*the source asks for 16-bit grey (a DICOM demultiplexer): one-component
	pictures then leave with their samples as they are, not cut to 8 bits*/
	Bool grey16;
	/*three components of the same size are luminance and differences, not
	red, green and blue: only the container knows*/
	Bool ycc;
	/*the source is a still picture: RGB is wanted, whatever is stored*/
	Bool to_rgb;
	/*XYZ colours, those of digital cinema; the table is made when needed*/
	Bool xyz;
	Float *xyz_linear;
	u8 *xyz_gamma;
	char *dsi;
} GF_J2KCtx;


/*16-bit grey, little endian, the stored value right-aligned: GPAC has no
such format, the DICOM demultiplexer and the windowing filter share it by
this value*/
#ifndef GF_PIXEL_GREY16
#define GF_PIXEL_GREY16 GF_4CC('G', 'R', '1', '6')
#endif

/*A sample on 8 bits, whatever its depth and sign.*/
static GFINLINE u8 j2kdec_sample(const opj_image_comp_t *c, u32 x, u32 y, Bool ycc)
{
	s32 v = c->data[(size_t)y * c->w + x];
	s32 max;
	if (c->sgnd) v += 1 << (c->prec - 1);
	if (c->prec == 8) return (u8) v;
	max = (s32) (((u32)1 << c->prec) - 1);
	if (v < 0) v = 0;
	if (v > max) v = max;
	/*the levels of video are powers of two: 940 in 10 bits is 235 in 8*/
	if (ycc && (c->prec > 8)) {
		v = (v + (1 << (c->prec - 9))) >> (c->prec - 8);
		return (v > 255) ? 255 : (u8) v;
	}
	return (u8) (((u64) v * 255 + max / 2) / max);
}

/*Luminance and differences, in any of the usual samplings, to 4:2:0.*/
static void j2kdec_write_yuv420(const opj_image_t *image, u32 width, u32 height, u8 *out)
{
	u32 c, x, y;
	for (y=0; y<height; y++)
		for (x=0; x<width; x++)
			*out++ = j2kdec_sample(&image->comps[0], x, y, GF_TRUE);

	for (c=1; c<3; c++) {
		const opj_image_comp_t *p = &image->comps[c];
		/*how many of its samples make one of the result*/
		u32 nx = (p->w == image->comps[0].w) ? 2 : 1;
		u32 ny = (p->h == image->comps[0].h) ? 2 : 1;
		for (y=0; y<height/2; y++) {
			for (x=0; x<width/2; x++) {
				u32 i, j, sum = 0;
				for (j=0; j<ny; j++)
					for (i=0; i<nx; i++)
						sum += j2kdec_sample(p, x*nx+i, y*ny+j, GF_TRUE);
				*out++ = (u8) ((sum + nx*ny/2) / (nx*ny));
			}
		}
	}
}

/*The same as RGB, for a still picture: sYCC has the matrix of BT.601 and the
full range (ISO/IEC 15444-1, annex M).*/
static void j2kdec_write_ycc_rgb(const opj_image_t *image, u32 width, u32 height, u32 line, u8 *out)
{
	u32 x, y, c;
	const opj_image_comp_t *b = &image->comps[1], *r = &image->comps[2];
	u32 bx = (b->w == image->comps[0].w) ? 0 : 1, by = (b->h == image->comps[0].h) ? 0 : 1;
	u32 rx = (r->w == image->comps[0].w) ? 0 : 1, ry = (r->h == image->comps[0].h) ? 0 : 1;
	for (y=0; y<height; y++) {
		u8 *dst = out + (size_t)y * line * 3;
		for (x=0; x<width; x++) {
			s32 l = j2kdec_sample(&image->comps[0], x, y, GF_FALSE) * 1024 + 512;
			s32 cb = (s32) j2kdec_sample(b, x>>bx, y>>by, GF_FALSE) - 128;
			s32 cr = (s32) j2kdec_sample(r, x>>rx, y>>ry, GF_FALSE) - 128;
			s32 v[3];
			v[0] = l + 1436*cr;
			v[1] = l - 352*cb - 731*cr;
			v[2] = l + 1815*cb;
			for (c=0; c<3; c++)
				*dst++ = (v[c] < 0) ? 0 : (v[c] > 261120) ? 255 : (u8) (v[c] >> 10);
		}
	}
}

/*Digital cinema (SMPTE ST 428-1): X, Y and Z to the power 1/2.6 on 12 bits,
52.37 cd/m2 at the most, white being at 48. To the colours of BT.709.*/
#define XYZ_STEPS	4096
static Bool j2kdec_write_xyz(GF_J2KCtx *ctx, const opj_image_t *image, u32 width, u32 height, u8 *out)
{
	static const Float m[9] = {3.2409699f, -1.5373832f, -0.4986108f, -0.9692436f, 1.8759675f, 0.0415551f, 0.0556301f, -0.2039770f, 1.0569715f};
	u32 i, c, x, y;
	if (!ctx->xyz_linear) {
		ctx->xyz_linear = gf_malloc(sizeof(Float) * XYZ_STEPS);
		ctx->xyz_gamma = gf_malloc(XYZ_STEPS);
		if (!ctx->xyz_linear || !ctx->xyz_gamma) return GF_FALSE;
		for (i=0; i<XYZ_STEPS; i++) {
			Double v = (Double) i / (XYZ_STEPS-1);
			ctx->xyz_linear[i] = (Float) (pow(v, 2.6) * 52.37 / 48.0);
			ctx->xyz_gamma[i] = (u8) (pow(v, 1/2.2) * 255 + 0.5);
		}
	}
	for (y=0; y<height; y++) {
		for (x=0; x<width; x++) {
			Float v[3];
			for (c=0; c<3; c++) {
				const opj_image_comp_t *p = &image->comps[c];
				s32 s = p->data[(size_t)y * p->w + x];
				if (p->sgnd) s += 1 << (p->prec - 1);
				if (p->prec > 12) s >>= (p->prec - 12);
				else s <<= (12 - p->prec);
				v[c] = ctx->xyz_linear[(s<0) ? 0 : (s>=XYZ_STEPS) ? XYZ_STEPS-1 : s];
			}
			for (c=0; c<3; c++) {
				Float l = m[3*c]*v[0] + m[3*c+1]*v[1] + m[3*c+2]*v[2];
				*out++ = ctx->xyz_gamma[(l<=0) ? 0 : (l>=1) ? XYZ_STEPS-1 : (u32) (l * (XYZ_STEPS-1) + 0.5f)];
			}
		}
	}
	return GF_TRUE;
}

static u32 j2kdec_stride(GF_J2KCtx *ctx)
{
	if (ctx->pixel_format == GF_PIXEL_YUV) return ctx->width;
	if (ctx->pixel_format == GF_PIXEL_GREY16) return ctx->width * 2;
	return ctx->width * 3;
}

static GF_Err j2kdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	const GF_PropertyValue *p;
	u32 enum_cs = 0;
	GF_J2KCtx *ctx = gf_filter_get_udta(filter);

	if (is_remove) {
		if (ctx->opid) {
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (! gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	/*what a demultiplexer that knows says of the three components*/
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_PIXFMT);
	ctx->ycc = (p && (p->value.uint == GF_PIXEL_YUV)) ? GF_TRUE : GF_FALSE;
	ctx->to_rgb = (p && !ctx->ycc) ? GF_TRUE : GF_FALSE;
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_COLR_PRIMARIES);
	ctx->xyz = (p && (p->value.uint == 10)) ? GF_TRUE : GF_FALSE;

	p = gf_filter_pid_get_property(pid, GF_PROP_PID_DECODER_CONFIG);
skip_dsi:
	if (p && p->value.data.ptr && p->value.data.size) {
		GF_BitStream *bs;
		u32 d4cc;
		Bool dsi_ok=GF_FALSE;
		u32 ex_crc = gf_crc_32(p->value.data.ptr, p->value.data.size);
		if (ctx->cfg_crc == ex_crc) {
			return GF_OK;
		}
		ctx->cfg_crc = ex_crc;

		//old gpac version used to store only the payload of ihdr in the dsi, but the new version exposes the entire jp2h (without box size and type) as dsi
		//so handle both on read
		d4cc = 0;
		if (p->value.data.size>8)
			d4cc = GF_4CC(p->value.data.ptr[4], p->value.data.ptr[5], p->value.data.ptr[6], p->value.data.ptr[7]);

		/*colr, when present, tells us sRGB (16) from sYCC (18) before a single
		frame has been decoded.*/
		{
			u32 sp = 0;
			const u8 *dp = (const u8 *) p->value.data.ptr;
			while (sp + 8 <= p->value.data.size) {
				u32 bsz = ((u32)dp[sp]<<24) | ((u32)dp[sp+1]<<16) | ((u32)dp[sp+2]<<8) | dp[sp+3];
				u32 bty = GF_4CC(dp[sp+4], dp[sp+5], dp[sp+6], dp[sp+7]);
				if ((bty==GF_4CC('c','o','l','r')) && (sp + 11 <= p->value.data.size)) {
					if (dp[sp+8]==1) /*meth 1: enumerated colour space*/
						enum_cs = ((u32)dp[sp+11]<<24) | ((u32)dp[sp+12]<<16) | ((u32)dp[sp+13]<<8) | dp[sp+14];
					break;
				}
				if (bsz < 8) break;
				sp += bsz;
			}
		}

		bs = gf_bs_new(p->value.data.ptr, p->value.data.size, GF_BITSTREAM_READ);
		if ((d4cc==GF_4CC('i','h','d','r')) || (d4cc==GF_4CC('c','o','l','r'))) {
			while (gf_bs_available(bs)) {
				u32 bsize = gf_bs_read_u32(bs);
				u32 btype = gf_bs_read_u32(bs);
				if (btype==GF_4CC('i','h','d','r')) {
					dsi_ok=GF_TRUE;
					break;
				}
				gf_bs_skip_bytes(bs, bsize-8);
			}
		} else if (d4cc==GF_4CC('j','2','k','H')) {
			dsi_ok=GF_FALSE;
		} else {
			dsi_ok=GF_TRUE;
		}
		if (dsi_ok) {
			ctx->height = gf_bs_read_u32(bs);
			ctx->width = gf_bs_read_u32(bs);
			ctx->nb_comp = gf_bs_read_u16(bs);
			ctx->bpp = 1 + gf_bs_read_u8(bs);
		}
		gf_bs_del(bs);

		//unrecognized DSI, setup from PID info
		if (!dsi_ok) {
			p = NULL;
			goto skip_dsi;
		}

		ctx->out_size = ctx->width * ctx->height * 3;

		/*Greyscale, grey+alpha and RGBA all leave as RGB: a GREYSCALE,
		ALPHAGREY or RGBA pid has no adaptation path to writegen in this build
		("No suitable filter to adapt caps"). Grey is
		replicated on the three channels, alpha is dropped.*/
		switch (ctx->nb_comp) {
		case 1:
		case 2:
		case 4:
			ctx->pixel_format = GF_PIXEL_RGB;
			break;
		case 3:
			/*The jp2h says which of the two three-component layouts this is:
			the colr box carries an enumerated colour space, 16 for sRGB and 18
			for sYCC. Getting it right here rather than on the first decoded
			frame is what lets an encoder be linked at all - the graph is
			resolved from the properties the pid declares at configure time,
			and a pid that says RGB is one mp4mx will happily take as
			uncompressed video, leaving the encoder unconnected.*/
			ctx->pixel_format = ((enum_cs == 18) && !ctx->to_rgb) ? GF_PIXEL_YUV : GF_PIXEL_RGB;
			if (enum_cs == 18) ctx->ycc = GF_TRUE;
			break;
		default:
			return GF_NOT_SUPPORTED;
		}
	} else {
		p = gf_filter_pid_get_property(pid, GF_PROP_PID_WIDTH);
		if (p) ctx->width = p->value.uint;
		p = gf_filter_pid_get_property(pid, GF_PROP_PID_HEIGHT);
		if (p) ctx->height = p->value.uint;
		ctx->nb_comp = 0;
		ctx->pixel_format = 0;
		/*A bare codestream has no jp2h: rfjp2 has read the SIZ marker and
		announces GREYSCALE, ALPHAGREY, RGB or RGBA from the component count.
		That property is copied below and the graph is resolved from it, so it
		must already say RGB here - correcting it in process() is too late, and
		a greyscale .j2c/.jhc then fails at writegen.*/
		p = gf_filter_pid_get_property(pid, GF_PROP_PID_PIXFMT);
		ctx->grey16 = (p && (p->value.uint == GF_PIXEL_GREY16)) ? GF_TRUE : GF_FALSE;
		if (ctx->grey16)
			ctx->pixel_format = GF_PIXEL_GREY16;
		else if (p)
			ctx->pixel_format = ctx->ycc ? GF_PIXEL_YUV : GF_PIXEL_RGB;
	}

	ctx->ipid = pid;
	if (!ctx->opid) {
		ctx->opid = gf_filter_pid_new(filter);
		gf_filter_pid_set_framing_mode(ctx->ipid, GF_TRUE);
	}
	//copy properties at init or reconfig
	gf_filter_pid_copy_properties(ctx->opid, ctx->ipid);
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_RAW) );

	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_WIDTH, &PROP_UINT(ctx->width) );
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_HEIGHT, &PROP_UINT(ctx->height) );
	if (ctx->pixel_format) {
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STRIDE, &PROP_UINT( j2kdec_stride(ctx) ) );
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_PIXFMT, &PROP_UINT(ctx->pixel_format) );
		if (ctx->xyz) {
			/*converted here*/
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_PRIMARIES, &PROP_UINT(1));
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_TRANSFER, &PROP_UINT(1));
		}
		/*full range, unless the container says otherwise*/
		if (!ctx->ycc || !gf_filter_pid_get_property(pid, GF_PROP_PID_COLR_RANGE))
			gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_COLR_RANGE, &PROP_BOOL(GF_TRUE) );
	}
	return GF_OK;
}

/**
sample error callback expecting a FILE* client object
*/
void error_callback(const char *msg, void *client_data)
{
	if (msg) {
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[OpenJPEG] Error %s", msg));
	} else {
		GF_LOG(GF_LOG_DEBUG, GF_LOG_CODEC, ("[OpenJPEG] coverage test\n"));
	}
}
/**
sample warning callback expecting a FILE* client object
*/
void warning_callback(const char *msg, void *client_data)
{
	if (msg) {
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[OpenJPEG] Warning %s", msg));
	} else {
		GF_LOG(GF_LOG_DEBUG, GF_LOG_CODEC, ("[OpenJPEG] coverage test\n"));
	}
}
/**
sample debug callback expecting no client object
*/
void info_callback(const char *msg, void *client_data)
{
	if (msg) {
		GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[OpenJPEG] Info %s", msg));
	} else {
		GF_LOG(GF_LOG_DEBUG, GF_LOG_CODEC, ("[OpenJPEG] coverage test\n"));
	}
}

#if OPENJP2
typedef struct
{
	char *data;
	u32 len, pos;
} OJP2Frame;

static OPJ_SIZE_T j2kdec_stream_read(void *out_buffer, OPJ_SIZE_T nb_bytes, void *user_data)
{
	OJP2Frame *frame = user_data;
	u32 remain;
	if (frame->pos == frame->len) return (OPJ_SIZE_T)-1;
	remain = frame->len - frame->pos;
	if (nb_bytes > remain) nb_bytes = remain;
	memcpy(out_buffer, frame->data + frame->pos, nb_bytes);
	frame->pos += (u32) nb_bytes;
	return nb_bytes;
}

static OPJ_OFF_T j2kdec_stream_skip(OPJ_OFF_T nb_bytes, void *user_data)
{
	OJP2Frame *frame = user_data;
	if (!user_data) return 0;

	if (nb_bytes < 0) {
		if (frame->pos == 0) return (OPJ_SIZE_T)-1;
		if (nb_bytes + (s32) frame->pos < 0) {
			nb_bytes = -frame->pos;
		}
	} else {
		u32 remain;
		if (frame->pos == frame->len) {
			return (OPJ_SIZE_T)-1;
		}
		remain = frame->len - frame->pos;
		if (nb_bytes > remain) {
			nb_bytes = remain;
		}
	}
	frame->pos += (u32) nb_bytes;
	return nb_bytes;
}

static OPJ_BOOL j2kdec_stream_seek(OPJ_OFF_T nb_bytes, void *user_data)
{
	OJP2Frame *frame = user_data;
	if (nb_bytes < 0 || nb_bytes > frame->pos) return OPJ_FALSE;
	frame->pos = (u32)nb_bytes;
	return OPJ_TRUE;
}
#endif


static GF_Err j2kdec_process(GF_Filter *filter)
{
	u32 i, x, y, w, h, size, pf;
	u8 *data, *buffer;
	opj_dparameters_t *parameters;	/* decompression parameters */
#if OPENJP2
	s32 res;
	opj_codec_t *codec = NULL;
	opj_stream_t * stream = NULL;
	OJP2Frame ojp2frame;
#else
	opj_event_mgr_t event_mgr;		/* event manager */
	opj_dinfo_t* dinfo = NULL;	/* handle to a decompressor */
	opj_cio_t *cio = NULL;
	opj_codestream_info_t cinfo;
#endif
	opj_image_t *image = NULL;
	u32 start_offset=0;
	GF_J2KCtx *ctx = gf_filter_get_udta(filter);
	GF_FilterPacket *pck, *pck_dst;
	Bool changed = GF_FALSE, subsampled, xyz, ycc;
	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck) {
		if (gf_filter_pid_is_eos(ctx->ipid))
			gf_filter_pid_set_eos(ctx->opid);
		return GF_OK;
	}
	data = (char *) gf_filter_pck_get_data(pck, &size);
	if (!data) {
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}

	if (size>=8) {
		if ((data[4]=='j') && (data[5]=='p') && (data[6]=='2') && (data[7]=='c'))
			start_offset = 8;
		/*A Motion JPEG 2000 sample may be a whole JP2 file rather than a bare
		codestream - ffmpeg's mjp2 muxer writes it that way, signature box then
		ftyp, jp2h and only then jp2c. Walk the boxes to the codestream instead
		of assuming it comes first; without this openjpeg reports "Expected a
		SOC marker" on every frame.*/
		else if ((data[4]=='j') && (data[5]=='P') && (data[6]==' ') && (data[7]==' ')) {
			u32 pos = 0;
			while (pos + 8 <= size) {
				u64 bsize = ((u32)data[pos]<<24) | ((u32)data[pos+1]<<16) | ((u32)data[pos+2]<<8) | (u8)data[pos+3];
				u32 btype = GF_4CC(data[pos+4], data[pos+5], data[pos+6], data[pos+7]);
				u32 hdr = 8;
				if (bsize==1) {
					if (pos + 16 > size) break;
					bsize = 0;
					{ u32 k; for (k=0; k<8; k++) bsize = (bsize<<8) | (u8)data[pos+8+k]; }
					hdr = 16;
				} else if (!bsize) {
					bsize = size - pos; /*box runs to the end*/
				}
				if (btype==GF_4CC('j','p','2','c')) {
					start_offset = pos + hdr;
					break;
				}
				if ((bsize < hdr) || (pos + bsize > size)) break;
				pos += (u32) bsize;
			}
		}
	}

	GF_SAFEALLOC(parameters, opj_dparameters_t);
	if (!parameters) return GF_OUT_OF_MEM;
	/* set decoding parameters to default values */
	opj_set_default_decoder_parameters(parameters);

#if OPENJP2
	codec = opj_create_decompress(OPJ_CODEC_J2K);
	if (codec) res = 1;
	else res=0;

	if (res) res = opj_set_info_handler(codec, info_callback, NULL);
	if (res) res = opj_set_warning_handler(codec, warning_callback, NULL);
	if (res) res = opj_set_error_handler(codec, error_callback, NULL);

	if (res) res = opj_setup_decoder(codec, parameters);

	stream = opj_stream_default_create(OPJ_STREAM_READ);
	opj_stream_set_read_function(stream, j2kdec_stream_read);
	opj_stream_set_skip_function(stream, j2kdec_stream_skip);
	opj_stream_set_seek_function(stream, j2kdec_stream_seek);
	ojp2frame.data = data+start_offset;
	ojp2frame.len = size-start_offset;
	ojp2frame.pos = 0;
	opj_stream_set_user_data(stream, &ojp2frame, NULL);
	opj_stream_set_user_data_length(stream, ojp2frame.len);

	if (res) res = opj_read_header(stream, codec, &image);
	if (res) res = opj_set_decode_area(codec, image, 0, 0, image->x1, image->y1);
	if (res) {
		res = opj_decode(codec, stream, image);
		if (!res) {
			GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[OpenJPEG] Decoding failed\n"));
			opj_image_destroy(image);
			image = NULL;
		}
	}

#else

	/* get a decoder handle for raw J2K frames*/
	dinfo = opj_create_decompress(CODEC_J2K);

	/* configure the event callbacks (not required) */
	memset(&event_mgr, 0, sizeof(opj_event_mgr_t));
	event_mgr.error_handler = error_callback;
	event_mgr.warning_handler = warning_callback;
	event_mgr.info_handler = info_callback;

	/* catch events using our callbacks and give a local context */
	opj_set_event_mgr((opj_common_ptr)dinfo, &event_mgr, stderr);

	/* setup the decoder decoding parameters using the current image and user parameters */
	opj_setup_decoder(dinfo, parameters);

	cio = opj_cio_open((opj_common_ptr)dinfo, data+start_offset, size-start_offset);
	/* decode the stream and fill the image structure */
	image = opj_decode_with_info(dinfo, cio, &cinfo);
#endif

	gf_free(parameters);
	if (!image) {
#if OPENJP2
		opj_stream_destroy(stream);
		opj_destroy_codec(codec);
#else
		opj_destroy_decompress(dinfo);
		opj_cio_close(cio);
#endif
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}

#if OPENJP2
	ctx->nb_comp = image->numcomps;
	w = image->x1;
	h = image->y1;
#else
	ctx->nb_comp = cinfo.numcomps;
	w = cinfo.image_w;
	h = cinfo.image_h;
#endif
	ctx->bpp = ctx->nb_comp * 8;
	if ((u64)ctx->width * ctx->height * 3 > (u64)GF_UINT_MAX) {
		return GF_BAD_PARAM;
	}
	ctx->out_size = ctx->width * ctx->height * 3;

	/*1, 2 and 4 components leave as RGB, see configure_pid*/
	switch (ctx->nb_comp) {
	case 1:
	case 2:
	case 3:
	case 4:
		pf = GF_PIXEL_RGB;
		break;
	default:
		opj_image_destroy(image);
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_NOT_SUPPORTED;
	}
	/*every component must have its samples, and those after the first the size
	of the picture or half of it; one without data was not decoded*/
	for (i=0; i<image->numcomps; i++) {
		const opj_image_comp_t *c = &image->comps[i];
		if (!c->data || !c->prec || (c->prec > 31) || !c->w || !c->h
			|| ((c->w != image->comps[0].w) && ((image->comps[0].w + 1) / 2 != c->w))
			|| ((c->h != image->comps[0].h) && ((image->comps[0].h + 1) / 2 != c->h))) {
			GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[OpenJPEG] Component %u is missing or has an unusual size\n", i));
			opj_image_destroy(image);
			opj_stream_destroy(stream);
			opj_destroy_codec(codec);
			gf_filter_pid_drop_packet(ctx->ipid);
			return GF_NOT_SUPPORTED;
		}
	}
	/*smaller second and third components are differences of colour*/
	subsampled = ((ctx->nb_comp>=3) && ((image->comps[1].w != image->comps[0].w) || (image->comps[1].h != image->comps[0].h)
		|| (image->comps[2].w != image->comps[0].w) || (image->comps[2].h != image->comps[0].h))) ? GF_TRUE : GF_FALSE;
	ycc = ((ctx->nb_comp>=3) && (subsampled || ctx->ycc)) ? GF_TRUE : GF_FALSE;
	if (ycc && !ctx->to_rgb) {
		pf = GF_PIXEL_YUV;
		ctx->out_size = 3*ctx->width*ctx->height/2;
		changed = GF_TRUE;
	}
	/*profiles 3 and 4 are those of digital cinema, always in XYZ*/
	xyz = ((pf == GF_PIXEL_RGB) && (ctx->nb_comp==3) && (ctx->xyz
		|| ((size > start_offset + 8) && !data[start_offset+6] && ((data[start_offset+7]==3) || (data[start_offset+7]==4))
			&& (image->comps[0].prec==12)))) ? GF_TRUE : GF_FALSE;
	if (ctx->grey16 && (ctx->nb_comp==1)) {
		pf = GF_PIXEL_GREY16;
		ctx->out_size = 2*ctx->width*ctx->height;
	}
	if (ctx->pixel_format!=pf) {
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_PIXFMT, &PROP_UINT(pf) );
		ctx->pixel_format = pf;
		changed = GF_TRUE;
	}
	if (ctx->width!=w) {
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_WIDTH, &PROP_UINT(w) );
		ctx->width = w;
		changed = GF_TRUE;
	}
	if (ctx->height!=h) {
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_HEIGHT, &PROP_UINT(h) );
		ctx->height = h;
		changed = GF_TRUE;
	}
	if (changed) {
		if ((u64)ctx->width * ctx->height * 3 > (u64)GF_UINT_MAX) {
			return GF_BAD_PARAM;
		}
		/*A YUV 4:2:0 frame is w*h*3/2, not w*h*3: the subsampled case above had
		already worked that out, and this line used to undo it. The packet was
		then allocated three times too large and only half written, so what
		reached the rest of the graph was half a picture followed by whatever
		the allocator had left there.*/
		ctx->out_size = (ctx->pixel_format == GF_PIXEL_YUV)
			? (ctx->width * ctx->height * 3 / 2)
			: (ctx->pixel_format == GF_PIXEL_GREY16)
			? (ctx->width * ctx->height * 2)
			: (ctx->width * ctx->height * 3);
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STRIDE, &PROP_UINT( j2kdec_stride(ctx) ) );
	}

#if OPENJP2
	opj_end_decompress(codec, stream);
	opj_stream_destroy(stream);
	stream = NULL;
	opj_destroy_codec(codec);
	codec = NULL;
#else
	/* close the byte stream */
	opj_cio_close(cio);
	cio = NULL;

	/* gf_free( remaining structures */
	if(dinfo) {
		opj_destroy_decompress(dinfo);
		dinfo = NULL;
	}
#endif

	pck_dst = gf_filter_pck_new_alloc(ctx->opid, ctx->out_size, &buffer);
	if (!pck_dst) return GF_OUT_OF_MEM;

	/*the size announced comes from the codestream: never read a component
	further than what it has*/
	w = MIN(ctx->width, image->comps[0].w);
	h = MIN(ctx->height, image->comps[0].h);
	if ((w != ctx->width) || (h != ctx->height))
		memset(buffer, 0, ctx->out_size);

	if (ctx->pixel_format == GF_PIXEL_GREY16) {
		/*the samples as they are, little endian; a signed one keeps its two's
		complement bits, for the windowing filter to extend*/
		for (y=0; y<h; y++) {
			for (x=0; x<w; x++) {
				u16 v = (u16) image->comps[0].data[(size_t)y * image->comps[0].w + x];
				buffer[2*(y*ctx->width+x)] = (u8) (v & 0xFF);
				buffer[2*(y*ctx->width+x)+1] = (u8) (v >> 8);
			}
		}
	}
	else if ((ctx->pixel_format == GF_PIXEL_YUV) && (w == ctx->width) && (h == ctx->height)) {
		j2kdec_write_yuv420(image, w, h, buffer);
	}
	else if (xyz && (w == ctx->width) && (h == ctx->height)) {
		if (!j2kdec_write_xyz(ctx, image, w, h, buffer))
			memset(buffer, 0, ctx->out_size);
	}
	else if ((ctx->pixel_format == GF_PIXEL_RGB) && ycc) {
		j2kdec_write_ycc_rgb(image, w, h, ctx->width, buffer);
	}
	else if (ctx->pixel_format == GF_PIXEL_RGB) {
		/*grey (and grey+alpha) replicated on R, G and B; alpha dropped, see
		configure_pid*/
		u32 c, g = (ctx->nb_comp >= 3) ? 1 : 0;
		for (y=0; y<h; y++) {
			u8 *line = buffer + (size_t)y * ctx->width * 3;
			for (x=0; x<w; x++)
				for (c=0; c<3; c++)
					*line++ = j2kdec_sample(&image->comps[c*g], x, y, GF_FALSE);
		}
	}
	else {
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[OpenJPEG] Unsupported layout of components\n"));
		memset(buffer, 0, ctx->out_size);
	}

	opj_image_destroy(image);
	image = NULL;

	if (gf_filter_pck_get_seek_flag(pck)) {
		gf_filter_pck_discard(pck_dst);
	} else {
		gf_filter_pck_merge_properties(pck, pck_dst);
		gf_filter_pck_set_dependency_flags(pck_dst, 0);
		gf_filter_pck_send(pck_dst);
	}
	gf_filter_pid_drop_packet(ctx->ipid);
	return GF_OK;
}

static GF_Err j2kdec_initialize(GF_Filter *filter)
{
#ifdef GPAC_ENABLE_COVERAGE
	if (gf_sys_is_cov_mode()) {
		error_callback(NULL, NULL);
		warning_callback(NULL, NULL);
		info_callback(NULL, NULL);
#if OPENJP2
		j2kdec_stream_skip(0, NULL);
#endif
	}
#endif
	return GF_OK;
}

static void j2kdec_finalize(GF_Filter *filter)
{
	GF_J2KCtx *ctx = gf_filter_get_udta(filter);
	if (ctx->xyz_linear) gf_free(ctx->xyz_linear);
	if (ctx->xyz_gamma) gf_free(ctx->xyz_gamma);
}

static const GF_FilterCapability J2KCaps[] =
{
	CAP_UINT(GF_CAPS_INPUT,GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
	CAP_UINT(GF_CAPS_INPUT,GF_PROP_PID_CODECID, GF_CODECID_J2K),
	CAP_BOOL(GF_CAPS_INPUT_EXCLUDED, GF_PROP_PID_UNFRAMED, GF_TRUE),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_RAW),
};

GF_FilterRegister J2KRegister = {
	.name = "j2kdec",
#ifdef OPENJPEG_VERSION
	.version = ""OPENJPEG_VERSION,
#elif OPENJP2
	.version = "2.x",
#else
	.version = "1.x",
#endif
	GF_FS_SET_DESCRIPTION("OpenJPEG2000 decoder")
	GF_FS_SET_HELP("This filter decodes JPEG2000 streams through OpenJPEG2000 library.")
	.private_size = sizeof(GF_J2KCtx),
	.priority = 1,
	SETCAPS(J2KCaps),
	.initialize = j2kdec_initialize,
	.finalize = j2kdec_finalize,
	.configure_pid = j2kdec_configure_pid,
	.process = j2kdec_process,
	.hint_class_type = GF_FS_CLASS_DECODER
};

#endif

const GF_FilterRegister * EMSCRIPTEN_KEEPALIVE j2kdec_register(GF_FilterSession *session)
{
#ifdef GPAC_HAS_JP2
	return &J2KRegister;
#else
	return NULL;
#endif
}

/*Bevara: side modules register their own filters at load time.*/
#include "filter_register.h"
__attribute__((constructor))
void register_j2kdec(void) {
    gf_filter_auto_register("j2kdec", j2kdec_register);
}
