// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 Cosmin Tanislav
 *
 * IFE CSID and VFE cam_hw_intf over the CAMSS hardware API.
 */

#include <linux/component.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <camss-hw.h>

#include "cam_compat.h"
#include "camera_main.h"
#include "cam_debug_util.h"
#include "cam_isp_hw_mgr_intf.h"
#include "cam_soc_util.h"
#include "cam_ife_csid_common.h"
#include "cam_ife_csid_hw_intf.h"
#include "cam_ife_csid_hw_ver2.h"
#include "cam_isp_hw.h"
#include "cam_irq_controller.h"
#include "cam_vfe_hw_intf.h"
#include "cam_cpas_api.h"
#include "cam_vfe_soc.h"
#include "cam_vfe_top_common.h"
#include "cam_vfe_bus_ver3.h"
#include "cam_tasklet_util.h"

MODULE_IMPORT_NS("QCOM_CAMSS");

#define CAM_ISP_CAMSS_NUM_HW		5
#define CAM_ISP_CAMSS_EVT_MAX		256
#define CAM_ISP_CAMSS_NUM_FULL		3
#define CAM_ISP_CAMSS_RDI_MAX		5
#define CAM_ISP_CAMSS_LITE_RDI_MAX	4
#define CAM_ISP_CAMSS_RDI_UNPACK_MAX	3
#define CAM_ISP_CAMSS_OUT_MAX		25
#define CAM_ISP_CAMSS_IN_MAX		5
#define CAM_ISP_CAMSS_PLANES		2
#define CAM_ISP_CAMSS_MID_MAX		4
#define CAM_ISP_CAMSS_OUT_RES_MAX(hw)	(CAM_ISP_IFE_OUT_RES_BASE + ((hw)->lite ? 34 : 37))
#define CAM_ISP_CAMSS_RDI_FRAME_WIDTH	0xFFFF
#define CAM_ISP_CAMSS_RDI_FRAME_STRIDE	0xFFFF
#define CAM_ISP_CAMSS_PACK_ALIGN_SHIFT	5
#define CAM_ISP_CAMSS_UBWC_COMP_EN	BIT(1)
#define CAM_ISP_CAMSS_BUS_IMAGE_SIZE	BIT(31)
#define CAM_ISP_CAMSS_FCG_TYPE_REGS	2
#define CAM_ISP_CAMSS_FCG_REGS		2
#define CAM_ISP_CAMSS_EPOCH_FACTOR	50
#define CAM_ISP_CAMSS_DECODE_PAYLOAD	0xF
#define CAM_ISP_CAMSS_VC_MAX		0x1F
#define CAM_ISP_CAMSS_DT_MAX		0x3F
#define CAM_ISP_CAMSS_CSID_TOP_BASE	1
#define CAM_ISP_CAMSS_VFE_CAMNOC_BASE	1
#define CAM_ISP_CAMSS_NO_IN_CORE	0xFFFF
/* CSID buf done bit of SFE line 0, comp_done_mask in cam_sfe880.h */
#define CAM_ISP_CAMSS_SFE_DONE_SHIFT	17

#define CAM_ISP_CAMSS_RX_LANE_OVERFLOW	(IFE_CSID_VER2_RX_LANE0_FIFO_OVERFLOW | \
					 IFE_CSID_VER2_RX_LANE1_FIFO_OVERFLOW | \
					 IFE_CSID_VER2_RX_LANE2_FIFO_OVERFLOW | \
					 IFE_CSID_VER2_RX_LANE3_FIFO_OVERFLOW)
#define CAM_ISP_CAMSS_PATH_ILLEGAL_PROG	BIT(0)
#define CAM_ISP_CAMSS_PATH_FRAME_SIZE	(BIT(13) | BIT(14))
#define CAM_ISP_CAMSS_PATH_OVERFLOW	BIT(19)
#define CAM_ISP_CAMSS_PATH_OUT_OF_SYNC	BIT(28)
#define CAM_ISP_CAMSS_OUT_OF_SYNC_MAX	3
#define CAM_ISP_CAMSS_TOP_SENSOR_SWITCH	BIT(1)
#define CAM_ISP_CAMSS_TOP_VOTE_UP_LATE	BIT(19)
#define CAM_ISP_CAMSS_TOP_LINE_BUF	BIT(20)

/* Packer encoding of the VFE bus ver3 write masters, cam_vfe_bus_ver3.c */
enum cam_isp_camss_packer {
	CAM_ISP_CAMSS_PACKER_PLAIN_128,
	CAM_ISP_CAMSS_PACKER_PLAIN_8,
	CAM_ISP_CAMSS_PACKER_PLAIN_8_ODD_EVEN,
	CAM_ISP_CAMSS_PACKER_PLAIN_8_LSB_MSB_10,
	CAM_ISP_CAMSS_PACKER_PLAIN_8_LSB_MSB_10_ODD_EVEN,
	CAM_ISP_CAMSS_PACKER_PLAIN_16_10BPP,
	CAM_ISP_CAMSS_PACKER_PLAIN_16_12BPP,
	CAM_ISP_CAMSS_PACKER_PLAIN_16_14BPP,
	CAM_ISP_CAMSS_PACKER_PLAIN_16_16BPP,
	CAM_ISP_CAMSS_PACKER_PLAIN_32,
	CAM_ISP_CAMSS_PACKER_PLAIN_64,
	CAM_ISP_CAMSS_PACKER_TP_10,
	CAM_ISP_CAMSS_PACKER_MIPI10,
	CAM_ISP_CAMSS_PACKER_MIPI12,
	CAM_ISP_CAMSS_PACKER_MIPI14,
	CAM_ISP_CAMSS_PACKER_MIPI20,
	CAM_ISP_CAMSS_PACKER_PLAIN32_20BPP,
	CAM_ISP_CAMSS_PACKER_MAX,
};

struct cam_isp_camss_path {
	struct cam_isp_resource_node node;
	struct camss_hw_path_cfg cfg;
	uint32_t cid;
	uint32_t start_line;
	uint32_t end_line;
	bool binned;
	bool unpack_msb;
	bool handle_camif_irq;
	bool forward_sof;
	bool discarding;
	bool skip_discard;
	uint32_t discard_frames;
	uint32_t sof_cnt;
	uint32_t sec_evt;
	atomic_t out_of_sync_cnt;
};

struct cam_isp_camss_in {
	struct cam_isp_resource_node node;
	uint32_t first_line;
	uint32_t last_line;
	uint32_t epoch_factor;
	bool binned;
	bool frame_irqs;
};

enum cam_isp_camss_evt_kind {
	CAM_ISP_CAMSS_EVT_PATH,
	CAM_ISP_CAMSS_EVT_INPUT_SOF,
	CAM_ISP_CAMSS_EVT_BUF_DONE,
	CAM_ISP_CAMSS_EVT_ERROR,
	CAM_ISP_CAMSS_EVT_VFE_ERROR,
	CAM_ISP_CAMSS_EVT_VFE_FRAME,
};

struct cam_isp_camss_evt {
	struct list_head list;
	enum cam_isp_camss_evt_kind kind;
	union {
		struct {
			enum camss_hw_path path;
			enum cam_isp_hw_event_type type;
			u64 qtimer_ns;
			u64 boot_ns;
		} path;
		struct {
			unsigned int comp;
			unsigned int wm;
			u32 last_addr;
		} buf_done;
		struct {
			enum camss_hw_err_src src;
			enum camss_hw_path path;
			u32 status;
			bool fatal;
		} error;
		struct camss_hw_vfe_err vfe_error;
		struct {
			u32 events;
			u64 sof_ns;
			u64 boot_ns;
		} vfe_frame;
	};
};

enum cam_isp_camss_fsm {
	CAM_ISP_CAMSS_FSM_SOF,
	CAM_ISP_CAMSS_FSM_EPOCH,
	CAM_ISP_CAMSS_FSM_EOF,
	CAM_ISP_CAMSS_FSM_MAX,
};

/*
 * A VFE output port, its write masters by plane, its completion group, and
 * the page fault mid and pid values that name it
 */
struct cam_isp_camss_port {
	uint32_t res_type;
	uint8_t wm[CAM_ISP_CAMSS_PLANES];
	uint8_t num_wm;
	uint8_t comp;
	uint8_t mid[CAM_ISP_CAMSS_MID_MAX];
	uint8_t num_mid;
	uint64_t pid_mask;
};

/*
 * vfe880_bus_hw_info and vfe880_out_port_mid, RDIs first so that port n of
 * either table is RDI n
 */
static const struct cam_isp_camss_port cam_isp_camss_full_ports[] = {
	{ CAM_ISP_IFE_OUT_RES_RDI_0,		{ 23 },		1, 12,
	  { 34 }, 1, 0x700 },
	{ CAM_ISP_IFE_OUT_RES_RDI_1,		{ 24 },		1, 13,
	  { 35 }, 1, 0x700 },
	{ CAM_ISP_IFE_OUT_RES_RDI_2,		{ 25 },		1, 14,
	  { 36 }, 1, 0x700 },
	{ CAM_ISP_IFE_OUT_RES_FULL,		{ 0, 1 },	2, 0,
	  { 8, 9, 10, 11 }, 4, 0x70000 },
	{ CAM_ISP_IFE_OUT_RES_DS4,		{ 2 },		1, 0,
	  { 11 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_DS16,		{ 3 },		1, 0,
	  { 12 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_RAW_DUMP,		{ 10 },		1, 3,
	  { 32, 33 }, 2, 0x700 },
	{ CAM_ISP_IFE_OUT_RES_FD,		{ 8, 9 },	2, 2,
	  { 27, 28, 29 }, 3, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_2PD,		{ 20 },		1, 11,
	  { 8 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_TL_BG,	{ 13 },		1, 5,
	  { 18 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_CAF,	{ 16 },		1, 7,
	  { 21 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_AWB_BG,	{ 14 },		1, 6,
	  { 19 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_BHIST,	{ 12 },		1, 4,
	  { 17 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_BAYER_RS,	{ 18 },		1, 9,
	  { 23 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_IHIST,	{ 19 },		1, 10,
	  { 24 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_FULL_DISP,	{ 4, 5 },	2, 1,
	  { 12, 13, 14, 15 }, 4, 0x70000 },
	{ CAM_ISP_IFE_OUT_RES_DS4_DISP,		{ 6 },		1, 1,
	  { 13 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_DS16_DISP,	{ 7 },		1, 1,
	  { 14 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_PREPROCESS_2PD,	{ 21 },		1, 11,
	  { 9 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_AWB_BFW,		{ 15 },		1, 6,
	  { 20 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_PDAF_PARSED_DATA,	{ 22 },		1, 11,
	  { 10 }, 1, 0x7000000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_AEC_BE,	{ 11 },		1, 4,
	  { 16 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_LTM_STATS,	{ 26 },		1, 3,
	  { 25, 26 }, 2, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_GTM_BHIST,	{ 17 },		1, 8,
	  { 22 }, 1, 0x700000 },
	{ CAM_ISP_IFE_OUT_RES_STATS_ALSC,	{ 27 },		1, 15,
	  { 30 }, 1, 0x700000 },
};

/* vfe_lite88x_bus_hw_info, which gives no pid_mask */
static const struct cam_isp_camss_port cam_isp_camss_lite_ports[] = {
	{ CAM_ISP_IFE_OUT_RES_RDI_0,		{ 0 },		1, 1,
	  { 8 }, 1, 0x0 },
	{ CAM_ISP_IFE_OUT_RES_RDI_1,		{ 1 },		1, 2,
	  { 9 }, 1, 0x0 },
	{ CAM_ISP_IFE_OUT_RES_RDI_2,		{ 2 },		1, 3,
	  { 10 }, 1, 0x0 },
	{ CAM_ISP_IFE_OUT_RES_RDI_3,		{ 3 },		1, 4,
	  { 11 }, 1, 0x0 },
};

/* The PDAF ports take the PDLIB input, fed by the CSID PPP */
static const uint32_t cam_isp_camss_pdlib_ports[] = {
	CAM_ISP_IFE_OUT_RES_2PD,
	CAM_ISP_IFE_OUT_RES_PREPROCESS_2PD,
	CAM_ISP_IFE_OUT_RES_PDAF_PARSED_DATA,
};

/* @cfg.packer is the format packer, @ubwc_packer the one UBWC updates write */
struct cam_isp_camss_wm {
	struct camss_hw_wm_cfg cfg;
	uint32_t stride;
	uint32_t ubwc_packer;
	bool ubwc_updated;
};

struct cam_isp_camss_out {
	struct cam_isp_resource_node node;
	const struct cam_isp_camss_port *port;
	cam_hw_mgr_event_cb_func event_cb;
	void *event_cb_priv;
	struct cam_isp_camss_wm wm[CAM_ISP_CAMSS_PLANES];
	uint32_t num_wm;
	uint32_t format;
	uint32_t wm_mode;
	uint32_t acquired_width;
	bool use_wm_pack;
	bool update_format;
	bool limiter_enabled;
	bool cfg_done;
	bool hfr_cfg_done;
	bool is_dual;
	bool notify;
	bool comp_owner;
	bool disable_ubwc_comp;
	struct camss_hw_wm_hfr hfr;
};

struct cam_isp_camss_hw {
	struct camss *camss;
	struct camss_hw_pipe *pipe;
	spinlock_t lock;	/* protects res_state, the event callbacks, @pipe and @evt_free */
	void *tasklet;
	struct list_head evt_free;
	struct cam_isp_camss_evt evts[CAM_ISP_CAMSS_EVT_MAX];
	bool bound;
	bool lite;
	uint32_t num_rdi;
	uint32_t num_in;
	uint32_t num_out;
	uint32_t vfe_cdm_shift;

	struct cam_hw_intf csid_intf;
	struct cam_isp_hw_intf_data vfe_intf;

	cam_hw_mgr_event_cb_func csid_event_cb;
	void *csid_event_cb_priv;
	cam_hw_mgr_event_cb_func vfe_event_cb;
	void *vfe_event_cb_priv;

	struct camss_hw_rx_cfg rx;
	uint32_t rx_cnt;
	bool rx_enabled;
	bool rx_err_reported;

	struct cam_ife_csid_cid_data cid_data[CAM_IFE_CSID_CID_MAX];
	struct cam_isp_camss_path paths[CAMSS_HW_PATH_NUM];
	unsigned long path_avail;
	unsigned long path_mask;
	bool binning;
	bool lcr;
	u8 lcr_rdis;
	bool mup;

	bool sfe_ctx;
	bool offline;
	int sfe;
	void *sfe_done_ctrl;
	u32 sfe_done_regs[3];

	struct cam_isp_camss_in vfe_in[CAM_ISP_CAMSS_IN_MAX];
	enum camss_hw_path vfe_ts_path;
	enum cam_isp_camss_fsm vfe_fsm;
	bool vfe_overflow;
	struct cam_isp_camss_out out[CAM_ISP_CAMSS_OUT_MAX];
	int8_t wm_out[CAMSS_HW_WM_NUM];
	bool bus_err_on;

	struct cam_hw_soc_info csid_soc_info;
	struct cam_hw_info vfe_hw_info;
	struct cam_vfe_soc_private vfe_soc_private;
	struct cam_vfe_top_priv_common top_common;
	uint32_t vfe_open_cnt;
	bool vfe_cpas_registered;

	uint32_t csid_cpas_handle;
	uint32_t csid_open_cnt;
	uint64_t csid_clk_rate;
	bool csid_cpas_registered;

	uint32_t discard_cnt;

	enum camss_hw_sync sync;
	uint32_t dual_core;
};

static struct cam_isp_camss_hw cam_isp_camss_hw[CAM_ISP_CAMSS_NUM_HW];

/*
 * The SFE bus subscribes its completions on the CSID buf done controller.
 * CAMSS owns that register, so the controller runs over @sfe_done_regs,
 * which hold mask, clear and status in this order.
 */
static struct cam_irq_register_set cam_isp_camss_sfe_done_set = {
	.mask_reg_offset = 0x0,
	.clear_reg_offset = 0x4,
	.status_reg_offset = 0x8,
};

static struct cam_irq_controller_reg_info cam_isp_camss_sfe_done_info = {
	.num_registers = 1,
	.irq_reg_set = &cam_isp_camss_sfe_done_set,
	.clear_all_bitmask = 0xFFFFFFFF,
};
static uint64_t cam_isp_camss_qtime_to_boottime;

struct cam_isp_camss_level {
	enum cam_vote_level level;
	unsigned long rate;
};

/* VFE 880 core clock per vote level, ife0-2 clock-rates in pineapple-camera.dtsi */
static const struct cam_isp_camss_level cam_isp_camss_vfe_levels[] = {
	{ CAM_LOWSVS_VOTE, 466000000 },
	{ CAM_SVS_VOTE, 594000000 },
	{ CAM_SVSL1_VOTE, 675000000 },
	{ CAM_NOMINAL_VOTE, 785000000 },
	{ CAM_TURBO_VOTE, 785000000 },
};

/* ife-lite0-1 clock-rates in pineapple-camera.dtsi */
static const struct cam_isp_camss_level cam_isp_camss_vfe_lite_levels[] = {
	{ CAM_LOWSVS_VOTE, 400000000 },
	{ CAM_SVS_VOTE, 480000000 },
	{ CAM_SVSL1_VOTE, 480000000 },
	{ CAM_NOMINAL_VOTE, 480000000 },
	{ CAM_TURBO_VOTE, 480000000 },
};

static struct cam_isp_camss_hw *cam_isp_camss_vfe_hw(void *hw_priv)
{
	return ((struct cam_hw_info *)hw_priv)->core_info;
}

static struct cam_isp_camss_path *cam_isp_camss_to_path(
	struct cam_isp_camss_hw *hw, struct cam_isp_resource_node *res)
{
	unsigned int i;

	for_each_set_bit(i, &hw->path_avail, CAMSS_HW_PATH_NUM)
		if (res == &hw->paths[i].node)
			return &hw->paths[i];

	return NULL;
}

static enum camss_hw_path cam_isp_camss_path_id(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_path *path)
{
	return path - hw->paths;
}

/* CSID path of a cam_ife_pix_path_res_id, CAMSS_HW_PATH_NUM if absent */
static enum camss_hw_path cam_isp_camss_res_path(struct cam_isp_camss_hw *hw,
	uint32_t res_id)
{
	enum camss_hw_path p;

	if (res_id == CAM_IFE_PIX_PATH_RES_IPP)
		p = CAMSS_HW_PATH_IPP;
	else if (res_id == CAM_IFE_PIX_PATH_RES_PPP)
		p = CAMSS_HW_PATH_PPP;
	else if (res_id < CAM_IFE_PIX_PATH_RES_IPP)
		p = CAMSS_HW_PATH_RDI0 + res_id;
	else
		return CAMSS_HW_PATH_NUM;

	return test_bit(p, &hw->path_avail) ? p : CAMSS_HW_PATH_NUM;
}

static struct cam_isp_camss_out *cam_isp_camss_to_out(
	struct cam_isp_camss_hw *hw, struct cam_isp_resource_node *res)
{
	int i;

	for (i = 0; i < hw->num_out; i++)
		if (res == &hw->out[i].node)
			return &hw->out[i];

	return NULL;
}

static struct cam_isp_camss_in *cam_isp_camss_to_in(
	struct cam_isp_camss_hw *hw, struct cam_isp_resource_node *res)
{
	int i;

	for (i = 0; i < hw->num_in; i++)
		if (res == &hw->vfe_in[i].node)
			return &hw->vfe_in[i];

	return NULL;
}

static struct cam_isp_camss_in *cam_isp_camss_res_in(
	struct cam_isp_camss_hw *hw, uint32_t res_id)
{
	int i;

	for (i = 0; i < hw->num_in; i++)
		if (hw->vfe_in[i].node.res_id == res_id)
			return &hw->vfe_in[i];

	return NULL;
}

static void cam_isp_camss_set_state(struct cam_isp_camss_hw *hw,
	struct cam_isp_resource_node *res, enum cam_isp_resource_state state)
{
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	res->res_state = state;
	spin_unlock_irqrestore(&hw->lock, flags);
}

static bool cam_isp_camss_csid_cb(struct cam_isp_camss_hw *hw,
	struct cam_isp_resource_node *res, cam_hw_mgr_event_cb_func *cb,
	void **priv)
{
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	*cb = (!res || res->res_state == CAM_ISP_RESOURCE_STATE_STREAMING) ?
		hw->csid_event_cb : NULL;
	*priv = hw->csid_event_cb_priv;
	spin_unlock_irqrestore(&hw->lock, flags);

	return *cb;
}

/*
 * Mirrors cam_ife_csid_ver2_discard_sof_rdi_bottom_half(). The path stays
 * halted while it discards, so only the input SOF counts the frames.
 */
static void cam_isp_camss_discard_sof(struct cam_isp_camss_hw *hw,
	enum camss_hw_path p)
{
	struct cam_isp_camss_path *path;
	unsigned long flags;
	bool done = false;
	int rc = 0;

	if (p >= CAMSS_HW_PATH_NUM || !test_bit(p, &hw->path_avail))
		return;

	path = &hw->paths[p];

	spin_lock_irqsave(&hw->lock, flags);
	if (path->discarding && ++path->sof_cnt == path->discard_frames &&
	    hw->pipe) {
		rc = camss_hw_path_resume(hw->pipe, p);
		path->discarding = false;
		hw->discard_cnt--;
		done = true;
	}
	spin_unlock_irqrestore(&hw->lock, flags);

	if (!done)
		return;

	if (rc) {
		CAM_ERR(CAM_ISP, "CSID[%u] %s resume after %u frames failed rc %d",
			hw->csid_intf.hw_idx, path->node.res_name,
			path->discard_frames, rc);
		return;
	}

	CAM_DBG(CAM_ISP, "CSID[%u] %s resumed after %u frames",
		hw->csid_intf.hw_idx, path->node.res_name, path->discard_frames);
}

static void cam_isp_camss_path_event(struct cam_isp_camss_hw *hw,
	enum camss_hw_path path, enum cam_isp_hw_event_type evt,
	u64 qtimer_ns, u64 boot_ns)
{
	struct cam_isp_resource_node *res;
	struct cam_isp_sof_ts_data sof_ts;
	struct cam_isp_hw_event_info info;
	cam_hw_mgr_event_cb_func cb;
	bool secondary = false;
	void *priv;

	if (path >= CAMSS_HW_PATH_NUM || !test_bit(path, &hw->path_avail))
		return;

	res = &hw->paths[path].node;
	if (evt == CAM_ISP_HW_EVENT_SOF)
		secondary = hw->paths[path].sec_evt & CAM_IFE_CSID_EVT_SOF;
	else if (evt == CAM_ISP_HW_EVENT_EPOCH)
		secondary = hw->paths[path].sec_evt & CAM_IFE_CSID_EVT_EPOCH;

	if (evt == CAM_ISP_HW_EVENT_SOF && !hw->paths[path].forward_sof &&
	    !secondary)
		return;

	if (!cam_isp_camss_csid_cb(hw, res, &cb, &priv))
		return;

	sof_ts.sof_ts = qtimer_ns;
	sof_ts.boot_time = ns_to_timespec64(boot_ns);

	memset(&info, 0, sizeof(info));
	info.hw_type = CAM_ISP_HW_TYPE_CSID;
	info.hw_idx = hw->csid_intf.hw_idx;
	info.res_type = res->res_type;
	info.res_id = res->res_id;
	info.is_secondary_evt = secondary;
	info.event_data = &sof_ts;

	cb(priv, evt, &info);
}

static void cam_isp_camss_buf_done_run(struct cam_isp_camss_hw *hw,
	unsigned int comp, unsigned int wm, u32 last_addr)
{
	struct cam_isp_hw_bufdone_event_info done = {0};
	struct cam_isp_hw_event_info info;
	cam_hw_mgr_event_cb_func cb = NULL;
	struct cam_isp_camss_out *out;
	unsigned long flags;
	void *cb_priv;

	if (wm >= CAMSS_HW_WM_NUM || hw->wm_out[wm] < 0)
		return;

	out = &hw->out[hw->wm_out[wm]];

	spin_lock_irqsave(&hw->lock, flags);
	if (out->node.res_state == CAM_ISP_RESOURCE_STATE_STREAMING &&
	    out->notify)
		cb = out->event_cb;
	cb_priv = out->event_cb_priv;
	spin_unlock_irqrestore(&hw->lock, flags);

	if (!cb)
		return;

	done.res_id = out->node.res_id;
	done.comp_grp_id = comp;
	done.last_consumed_addr = last_addr;

	memset(&info, 0, sizeof(info));
	info.hw_type = CAM_ISP_HW_TYPE_VFE;
	info.hw_idx = out->node.hw_intf->hw_idx;
	info.res_type = out->node.res_type;
	info.res_id = out->node.res_id;
	info.event_data = &done;

	cb(cb_priv, CAM_ISP_HW_EVENT_DONE, &info);
}

/* Error types as cam_ife_csid_ver2 and the CSID 880 irq descriptors report them */
static uint32_t cam_isp_camss_rx_err_type(u32 status)
{
	uint32_t err_type = 0;

	if (status & CAM_ISP_CAMSS_RX_LANE_OVERFLOW)
		err_type |= CAM_ISP_HW_ERROR_CSID_LANE_FIFO_OVERFLOW;
	if (status & (IFE_CSID_VER2_RX_ERROR_CPHY_PH_CRC |
		      IFE_CSID_VER2_RX_ERROR_ECC))
		err_type |= CAM_ISP_HW_ERROR_CSID_PKT_HDR_CORRUPTED;
	if (status & IFE_CSID_VER2_RX_STREAM_UNDERFLOW)
		err_type |= CAM_ISP_HW_ERROR_CSID_MISSING_PKT_HDR_DATA;
	if (status & IFE_CSID_VER2_RX_UNBOUNDED_FRAME)
		err_type |= CAM_ISP_HW_ERROR_CSID_UNBOUNDED_FRAME;
	if (status & IFE_CSID_VER2_RX_CPHY_EOT_RECEPTION)
		err_type |= CAM_ISP_HW_ERROR_CSID_MISSING_EOT;
	if (status & IFE_CSID_VER2_RX_ERROR_CRC)
		err_type |= CAM_ISP_HW_ERROR_CSID_PKT_PAYLOAD_CORRUPTED;

	return err_type ? err_type : CAM_ISP_HW_ERROR_CSID_FATAL;
}

static uint32_t cam_isp_camss_path_err_type(u32 status)
{
	uint32_t err_type = 0;

	if (status & CAM_ISP_CAMSS_PATH_ILLEGAL_PROG)
		err_type |= CAM_ISP_HW_ERROR_CSID_FATAL;
	if (status & CAM_ISP_CAMSS_PATH_FRAME_SIZE)
		err_type |= CAM_ISP_HW_ERROR_CSID_FRAME_SIZE;
	if (status & CAM_ISP_CAMSS_PATH_OVERFLOW)
		err_type |= CAM_ISP_HW_ERROR_RECOVERY_OVERFLOW;

	return err_type;
}

static uint32_t cam_isp_camss_top_err_type(u32 status)
{
	uint32_t err_type = 0;

	if (status & CAM_ISP_CAMSS_TOP_SENSOR_SWITCH)
		err_type |= CAM_ISP_HW_ERROR_CSID_SENSOR_SWITCH_ERROR;
	if (status & CAM_ISP_CAMSS_TOP_VOTE_UP_LATE)
		err_type |= CAM_ISP_HW_ERROR_RECOVERY_OVERFLOW;
	if (status & CAM_ISP_CAMSS_TOP_LINE_BUF)
		err_type |= CAM_ISP_HW_ERROR_CSID_OUTPUT_FIFO_OVERFLOW;

	return err_type;
}

/*
 * Mirrors the SENSOR_SWITCH_OUT_OF_SYNC_FRAME_DROP handling of the IPP and
 * RDI bottom halves of cam_ife_csid_hw_ver2.c. The IPP always counts it
 * and turns the third one in a row into its error. An RDI reports other
 * path errors first, gives a subscribed frame drop as a secondary event,
 * and the primary RDI turns the third one in a row into an error.
 */
static uint32_t cam_isp_camss_out_of_sync(struct cam_isp_camss_hw *hw,
	enum camss_hw_path p, uint32_t err_type, bool *secondary)
{
	struct cam_isp_camss_path *path = &hw->paths[p];
	bool notify;

	*secondary = false;
	if (p == CAMSS_HW_PATH_IPP)
		return atomic_inc_return(&path->out_of_sync_cnt) >=
			CAM_ISP_CAMSS_OUT_OF_SYNC_MAX ?
			CAM_ISP_HW_ERROR_CSID_SENSOR_FRAME_DROP : err_type;

	if (err_type)
		return err_type;

	notify = path->sec_evt & CAM_IFE_CSID_EVT_SENSOR_SYNC_FRAME_DROP;
	*secondary = true;

	if (path->node.is_rdi_primary_res &&
	    atomic_inc_return(&path->out_of_sync_cnt) >=
	    CAM_ISP_CAMSS_OUT_OF_SYNC_MAX) {
		notify = true;
		*secondary = false;
	}

	return notify ? CAM_ISP_HW_ERROR_CSID_SENSOR_FRAME_DROP : 0;
}

static void cam_isp_camss_error_run(struct cam_isp_camss_hw *hw,
	enum camss_hw_err_src src, enum camss_hw_path path, u32 status,
	bool fatal)
{
	struct cam_isp_resource_node *res = NULL;
	struct cam_isp_hw_error_event_info err;
	struct cam_isp_hw_event_info info;
	cam_hw_mgr_event_cb_func cb;
	bool secondary = false;
	uint32_t err_type = 0;
	void *cb_priv;

	switch (src) {
	case CAMSS_HW_ERR_RX:
		if (hw->discard_cnt) {
			CAM_DBG(CAM_ISP, "CSID[%u] rx status 0x%x ignored while discarding",
				hw->csid_intf.hw_idx, status);
			return;
		}
		CAM_ERR(CAM_ISP, "CSID[%u] rx status 0x%x%s",
			hw->csid_intf.hw_idx, status, fatal ? " fatal" : "");
		if (fatal && !hw->rx_err_reported) {
			err_type = cam_isp_camss_rx_err_type(status);
			hw->rx_err_reported = true;
		}
		break;
	case CAMSS_HW_ERR_PATH:
		if (path >= CAMSS_HW_PATH_NUM || !test_bit(path, &hw->path_avail))
			return;
		res = &hw->paths[path].node;
		CAM_ERR(CAM_ISP, "CSID[%u] %s status 0x%x",
			hw->csid_intf.hw_idx, res->res_name, status);
		err_type = cam_isp_camss_path_err_type(status);
		if (status & CAM_ISP_CAMSS_PATH_OUT_OF_SYNC)
			err_type = cam_isp_camss_out_of_sync(hw, path, err_type,
				&secondary);
		break;
	case CAMSS_HW_ERR_TOP:
		CAM_ERR(CAM_ISP, "CSID[%u] top status 0x%x",
			hw->csid_intf.hw_idx, status);
		err_type = cam_isp_camss_top_err_type(status);
		break;
	}

	if (!err_type || !cam_isp_camss_csid_cb(hw, NULL, &cb, &cb_priv))
		return;

	memset(&err, 0, sizeof(err));
	err.err_type = err_type;

	memset(&info, 0, sizeof(info));
	info.hw_type = CAM_ISP_HW_TYPE_CSID;
	info.hw_idx = hw->csid_intf.hw_idx;
	info.res_type = CAM_ISP_RESOURCE_PIX_PATH;
	info.res_id = res ? res->res_id : 0;
	info.reg_val = status;
	info.is_secondary_evt = secondary;
	info.in_core_idx = hw->sfe >= 0 ? hw->sfe : CAM_ISP_CAMSS_NO_IN_CORE;
	info.event_data = &err;

	cb(cb_priv, CAM_ISP_HW_EVENT_ERROR, &info);
}

static void cam_isp_camss_vfe_report(struct cam_isp_camss_hw *hw,
	struct cam_isp_resource_node *res, uint32_t res_type, uint32_t res_id,
	uint32_t err_mask)
{
	struct cam_isp_hw_error_event_info err;
	struct cam_isp_hw_event_info info;
	cam_hw_mgr_event_cb_func cb = NULL;
	unsigned long flags;
	void *cb_priv;

	spin_lock_irqsave(&hw->lock, flags);
	if (!res || res->res_state == CAM_ISP_RESOURCE_STATE_STREAMING)
		cb = hw->vfe_event_cb;
	cb_priv = hw->vfe_event_cb_priv;
	spin_unlock_irqrestore(&hw->lock, flags);

	if (!cb)
		return;

	memset(&err, 0, sizeof(err));
	err.err_type = CAM_VFE_IRQ_STATUS_VIOLATION;
	err.err_mask = err_mask;

	memset(&info, 0, sizeof(info));
	info.hw_type = CAM_ISP_HW_TYPE_VFE;
	info.hw_idx = hw->csid_intf.hw_idx;
	info.res_type = res_type;
	info.res_id = res_id;
	info.event_data = &err;

	cb(cb_priv, CAM_ISP_HW_EVENT_ERROR, &info);
}

/*
 * Mirrors cam_vfe_bus_ver3_handle_err_irq_bottom_half(), one event per port
 * that holds a violating write master
 */
static void cam_isp_camss_bus_error(struct cam_isp_camss_hw *hw,
	const struct camss_hw_vfe_err *err)
{
	unsigned long wms = err->image_size_wms | err->ccif_wms;
	uint32_t err_mask = 0;
	bool reported = false;
	int i, j;

	CAM_ERR(CAM_ISP,
		"VFE[%u] bus status 0x%x image size 0x%x CCIF 0x%x constraint 0x%x",
		hw->csid_intf.hw_idx, err->bus, err->image_size_wms,
		err->ccif_wms, err->constraint_wms);

	if ((err->bus & CAM_ISP_CAMSS_BUS_IMAGE_SIZE) && !hw->lite &&
	    (err->image_size_wms & (BIT(21) | BIT(22))))
		err_mask = CAM_VFE_IRQ_ERR_MASK_HWPD_VIOLATION;

	for (i = 0; i < hw->num_out; i++) {
		struct cam_isp_camss_out *out = &hw->out[i];
		bool hit = false;

		for (j = 0; j < out->num_wm; j++)
			hit |= test_bit(out->port->wm[j], &wms);
		if (!hit)
			continue;

		cam_isp_camss_vfe_report(hw, NULL, CAM_ISP_RESOURCE_VFE_OUT,
			out->port->res_type, err_mask);
		reported = true;
	}

	if (!reported)
		cam_isp_camss_vfe_report(hw, NULL, CAM_ISP_RESOURCE_VFE_OUT,
			CAM_VFE_BUS_VER3_VFE_OUT_MAX, err_mask);
}

/* Mirrors the error bottom halves of cam_vfe_top_ver4 and cam_vfe_bus_ver3 */
static void cam_isp_camss_vfe_error_run(struct cam_isp_camss_hw *hw,
	const struct camss_hw_vfe_err *err)
{
	struct cam_isp_camss_in *camif;

	if (err->bus && READ_ONCE(hw->bus_err_on))
		cam_isp_camss_bus_error(hw, err);

	if (err->top) {
		CAM_ERR(CAM_ISP, "VFE[%u] top status 0x%x",
			hw->csid_intf.hw_idx, err->top);
		camif = cam_isp_camss_res_in(hw, CAM_ISP_HW_VFE_IN_CAMIF);
		if (camif)
			cam_isp_camss_vfe_report(hw, &camif->node,
				CAM_ISP_RESOURCE_VFE_IN, CAM_ISP_HW_VFE_IN_CAMIF, 0);
	}
}

/* The SFE bus top half runs from the CSID buf done interrupt in stock */
static void cam_isp_camss_sfe_done(void *priv, u32 lines, u64 boot_ns)
{
	struct cam_isp_camss_hw *hw = priv;

	if (!hw->sfe_done_ctrl)
		return;

	WRITE_ONCE(hw->sfe_done_regs[2], lines << CAM_ISP_CAMSS_SFE_DONE_SHIFT);
	cam_irq_controller_handle_irq(0, hw->sfe_done_ctrl, CAM_IRQ_EVT_GROUP_0);
}

static void cam_isp_camss_vfe_frame_event(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_in *camif, enum cam_isp_hw_event_type evt,
	u64 sof_ns, u64 boot_ns)
{
	struct cam_isp_sof_ts_data sof_ts;
	struct cam_isp_hw_event_info info;
	cam_hw_mgr_event_cb_func cb = NULL;
	unsigned long flags;
	void *cb_priv;

	spin_lock_irqsave(&hw->lock, flags);
	if (camif->node.res_state == CAM_ISP_RESOURCE_STATE_STREAMING)
		cb = hw->vfe_event_cb;
	cb_priv = hw->vfe_event_cb_priv;
	spin_unlock_irqrestore(&hw->lock, flags);

	if (!cb)
		return;

	sof_ts.sof_ts = sof_ns;
	sof_ts.boot_time = ns_to_timespec64(boot_ns);

	memset(&info, 0, sizeof(info));
	info.hw_type = CAM_ISP_HW_TYPE_VFE;
	info.hw_idx = hw->csid_intf.hw_idx;
	info.res_type = camif->node.res_type;
	info.res_id = camif->node.res_id;
	info.event_data = &sof_ts;

	cb(cb_priv, evt, &info);
}

/*
 * Mirrors cam_vfe_handle_frame_timing_irqs(). The state machine walks SOF,
 * EPOCH and EOF in order and reports each event it skips as missed.
 */
static void cam_isp_camss_vfe_frame_run(struct cam_isp_camss_hw *hw,
	u32 events, u64 sof_ns, u64 boot_ns)
{
	static const struct {
		u32 event;
		enum cam_isp_hw_event_type type;
	} fsm[CAM_ISP_CAMSS_FSM_MAX] = {
		[CAM_ISP_CAMSS_FSM_SOF] = { CAMSS_HW_EV_SOF, CAM_ISP_HW_EVENT_SOF },
		[CAM_ISP_CAMSS_FSM_EPOCH] = { CAMSS_HW_EV_EPOCH, CAM_ISP_HW_EVENT_EPOCH },
		[CAM_ISP_CAMSS_FSM_EOF] = { CAMSS_HW_EV_EOF, CAM_ISP_HW_EVENT_EOF },
	};
	struct cam_isp_camss_in *camif;
	int left = hweight32(events);

	camif = cam_isp_camss_res_in(hw, CAM_ISP_HW_VFE_IN_CAMIF);
	if (!camif || READ_ONCE(hw->vfe_overflow))
		return;

	while (left > 0) {
		const typeof(fsm[0]) *state = &fsm[hw->vfe_fsm];

		if (events & state->event) {
			left--;
			cam_isp_camss_vfe_frame_event(hw, camif, state->type,
				sof_ns, boot_ns);
		} else {
			CAM_WARN(CAM_ISP, "VFE[%u] missed %s",
				hw->csid_intf.hw_idx,
				cam_isp_hw_evt_type_to_string(state->type));
		}

		hw->vfe_fsm = (hw->vfe_fsm + 1) % CAM_ISP_CAMSS_FSM_MAX;
	}
}

static void cam_isp_camss_evt_run(struct cam_isp_camss_hw *hw,
	const struct cam_isp_camss_evt *evt)
{
	switch (evt->kind) {
	case CAM_ISP_CAMSS_EVT_PATH:
		cam_isp_camss_path_event(hw, evt->path.path, evt->path.type,
			evt->path.qtimer_ns, evt->path.boot_ns);
		break;
	case CAM_ISP_CAMSS_EVT_INPUT_SOF:
		cam_isp_camss_discard_sof(hw, evt->path.path);
		break;
	case CAM_ISP_CAMSS_EVT_BUF_DONE:
		cam_isp_camss_buf_done_run(hw, evt->buf_done.comp,
			evt->buf_done.wm, evt->buf_done.last_addr);
		break;
	case CAM_ISP_CAMSS_EVT_ERROR:
		cam_isp_camss_error_run(hw, evt->error.src, evt->error.path,
			evt->error.status, evt->error.fatal);
		break;
	case CAM_ISP_CAMSS_EVT_VFE_ERROR:
		cam_isp_camss_vfe_error_run(hw, &evt->vfe_error);
		break;
	case CAM_ISP_CAMSS_EVT_VFE_FRAME:
		cam_isp_camss_vfe_frame_run(hw, evt->vfe_frame.events,
			evt->vfe_frame.sof_ns, evt->vfe_frame.boot_ns);
		break;
	}
}

static void cam_isp_camss_evt_reset(struct cam_isp_camss_hw *hw)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&hw->lock, flags);
	INIT_LIST_HEAD(&hw->evt_free);
	for (i = 0; i < CAM_ISP_CAMSS_EVT_MAX; i++)
		list_add_tail(&hw->evts[i].list, &hw->evt_free);
	spin_unlock_irqrestore(&hw->lock, flags);
}

static void cam_isp_camss_evt_put(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_evt *evt)
{
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	list_add_tail(&evt->list, &hw->evt_free);
	spin_unlock_irqrestore(&hw->lock, flags);
}

static int cam_isp_camss_evt_bh(void *handler_priv, void *payload)
{
	struct cam_isp_camss_hw *hw = handler_priv;
	struct cam_isp_camss_evt *evt = payload;

	cam_isp_camss_evt_run(hw, evt);
	cam_isp_camss_evt_put(hw, evt);

	return 0;
}

/*
 * Stock queues the bottom half of every CSID and VFE interrupt on the
 * context tasklet, so the hw manager sees the events of a context in the
 * order their interrupts were handled
 */
static void cam_isp_camss_evt_queue(struct cam_isp_camss_hw *hw,
	const struct cam_isp_camss_evt *src)
{
	struct cam_isp_camss_evt *evt;
	unsigned long flags;
	void *tasklet, *cmd;

	spin_lock_irqsave(&hw->lock, flags);
	tasklet = hw->tasklet;
	evt = tasklet ? list_first_entry_or_null(&hw->evt_free,
		struct cam_isp_camss_evt, list) : NULL;
	if (evt)
		list_del_init(&evt->list);
	spin_unlock_irqrestore(&hw->lock, flags);

	if (!tasklet)
		return;

	if (!evt) {
		CAM_ERR_RATE_LIMIT(CAM_ISP, "CSID[%u] event %u dropped, no free payload",
			hw->csid_intf.hw_idx, src->kind);
		return;
	}

	if (cam_tasklet_get_cmd(tasklet, &cmd)) {
		cam_isp_camss_evt_put(hw, evt);
		return;
	}

	*evt = *src;
	cam_tasklet_enqueue_cmd(tasklet, cmd, hw, evt, cam_isp_camss_evt_bh);
}

static void cam_isp_camss_path_op(void *priv, enum camss_hw_path path,
	enum cam_isp_hw_event_type type, u64 qtimer_ns, u64 boot_ns)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_PATH,
		.path = { path, type, qtimer_ns, boot_ns },
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static void cam_isp_camss_sof(void *priv, enum camss_hw_path path,
			      u64 qtimer_ns, u64 boot_ns)
{
	cam_isp_camss_path_op(priv, path, CAM_ISP_HW_EVENT_SOF, qtimer_ns,
		boot_ns);
}

static void cam_isp_camss_input_sof(void *priv, enum camss_hw_path path,
				    u64 boot_ns)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_INPUT_SOF,
		.path = { .path = path },
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static void cam_isp_camss_epoch(void *priv, enum camss_hw_path path,
				u64 boot_ns)
{
	cam_isp_camss_path_op(priv, path, CAM_ISP_HW_EVENT_EPOCH, 0, boot_ns);
}

static void cam_isp_camss_eof(void *priv, enum camss_hw_path path,
			      u64 boot_ns)
{
	cam_isp_camss_path_op(priv, path, CAM_ISP_HW_EVENT_EOF, 0, boot_ns);
}

static void cam_isp_camss_rup_done(void *priv, enum camss_hw_path path,
				   u64 boot_ns)
{
	cam_isp_camss_path_op(priv, path, CAM_ISP_HW_EVENT_REG_UPDATE, 0,
		boot_ns);
}

static void cam_isp_camss_buf_done(void *priv, unsigned int comp,
				   unsigned int wm, u32 last_addr,
				   u64 boot_ns)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_BUF_DONE,
		.buf_done = { comp, wm, last_addr },
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static void cam_isp_camss_error(void *priv, enum camss_hw_err_src src,
				enum camss_hw_path path, u32 status,
				bool fatal)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_ERROR,
		.error = { src, path, status, fatal },
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static void cam_isp_camss_vfe_error(void *priv,
	const struct camss_hw_vfe_err *err)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_VFE_ERROR,
		.vfe_error = *err,
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static void cam_isp_camss_vfe_frame(void *priv, u32 events, u64 sof_ns,
				    u64 boot_ns)
{
	struct cam_isp_camss_evt evt = {
		.kind = CAM_ISP_CAMSS_EVT_VFE_FRAME,
		.vfe_frame = { events, sof_ns, boot_ns },
	};

	cam_isp_camss_evt_queue(priv, &evt);
}

static const struct camss_hw_ops cam_isp_camss_ops = {
	.sof = cam_isp_camss_sof,
	.input_sof = cam_isp_camss_input_sof,
	.epoch = cam_isp_camss_epoch,
	.eof = cam_isp_camss_eof,
	.rup_done = cam_isp_camss_rup_done,
	.buf_done = cam_isp_camss_buf_done,
	.sfe_done = cam_isp_camss_sfe_done,
	.error = cam_isp_camss_error,
	.vfe_error = cam_isp_camss_vfe_error,
	.vfe_frame = cam_isp_camss_vfe_frame,
};

static int cam_isp_camss_csid_get_caps(void *hw_priv,
	void *get_hw_cap_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_ife_csid_hw_caps *caps = get_hw_cap_args;

	caps->num_rdis = hw->num_rdi;
	caps->num_pix = hw->lite ? 0 : 1;
	caps->num_ppp = hw->lite ? 0 : 1;
	caps->major_version = 6;
	caps->minor_version = 8;
	caps->version_incr = 0;
	caps->sfe_ipp_input_rdi_res = hw->lite ? 0 : BIT(CAM_IFE_PIX_PATH_RES_RDI_0);
	caps->is_lite = hw->lite;
	caps->global_reset_en = false;
	caps->rup_en = true;
	caps->only_master_rup = true;
	caps->camif_irq_support = true;
	caps->is_ife_sfe_mapped = true;

	return 0;
}

static bool cam_isp_camss_need_unpack(struct cam_isp_camss_hw *hw,
	uint32_t res_id, uint32_t format)
{
	if (hw->lite || res_id >= CAM_ISP_CAMSS_RDI_UNPACK_MAX)
		return false;

	switch (format) {
	case CAM_FORMAT_MIPI_RAW_10:
	case CAM_FORMAT_MIPI_RAW_12:
	case CAM_FORMAT_MIPI_RAW_14:
	case CAM_FORMAT_PLAIN16_10:
	case CAM_FORMAT_PLAIN16_12:
	case CAM_FORMAT_PLAIN16_14:
	case CAM_FORMAT_PLAIN16_16:
		return true;
	default:
		return false;
	}
}

static bool cam_isp_camss_in_tpg(uint32_t res_type)
{
	return res_type >= CAM_ISP_IFE_IN_RES_CPHY_TPG_0 &&
		res_type <= CAM_ISP_IFE_IN_RES_CPHY_TPG_2;
}

static int cam_isp_camss_check_reserve(struct cam_isp_camss_hw *hw,
	struct cam_csid_hw_reserve_resource_args *args)
{
	struct cam_isp_in_port_generic_info *in = args->in_port;
	uint32_t idx = hw->csid_intf.hw_idx;
	uint32_t phy_sel, i;

	if (args->res_type != CAM_ISP_RESOURCE_PIX_PATH ||
	    cam_isp_camss_res_path(hw, args->res_id) == CAMSS_HW_PATH_NUM) {
		CAM_ERR(CAM_ISP, "CSID[%u] res_type %u res_id %u unsupported",
			idx, args->res_type, args->res_id);
		return -EINVAL;
	}

	if (!in)
		return -EINVAL;

	/* Mirrors cam_ife_csid_ver2_in_port_validate(), offline has no receiver */
	if (args->is_offline) {
		if (hw->lite || args->res_id != CAM_IFE_PIX_PATH_RES_RDI_0 ||
		    args->sfe_inline_shdr) {
			CAM_ERR(CAM_ISP, "CSID[%u] offline path %u unsupported",
				idx, args->res_id);
			return -EOPNOTSUPP;
		}
		return 0;
	}

	if (cam_ife_csid_check_in_port_args(args, idx))
		return -EINVAL;

	phy_sel = in->res_type & 0xFF;
	if ((phy_sel < 1 || phy_sel > CAM_ISP_IFE_IN_RES_PHY_5 - CAM_ISP_IFE_IN_RES_BASE) &&
	    !cam_isp_camss_in_tpg(in->res_type)) {
		CAM_ERR(CAM_ISP, "CSID[%u] in 0x%x unsupported, PHY and CPHY TPG inputs only",
			idx, in->res_type);
		return -EINVAL;
	}

	if (!in->num_valid_vc_dt ||
	    in->num_valid_vc_dt > CAM_IFE_CSID_MULTI_VC_DT_GRP_MAX ||
	    (args->sfe_inline_shdr && (!args->sfe_en ||
	     args->res_id > CAM_IFE_PIX_PATH_RES_RDI_2)) ||
	    (args->sfe_en && hw->lite) ||
	    (args->out_port && args->out_port->secure_mode)) {
		CAM_ERR(CAM_ISP,
			"CSID[%u] path %u vc_dt %u shdr %u sfe %u secure %u unsupported",
			idx, args->res_id, in->num_valid_vc_dt,
			args->sfe_inline_shdr, args->sfe_en,
			args->out_port ? args->out_port->secure_mode : 0);
		return -EOPNOTSUPP;
	}

	for (i = 0; i < in->num_valid_vc_dt; i++) {
		if (in->vc[i] > CAM_ISP_CAMSS_VC_MAX ||
		    in->dt[i] > CAM_ISP_CAMSS_DT_MAX) {
			CAM_ERR(CAM_ISP, "CSID[%u] path %u vc %u dt 0x%x invalid",
				idx, args->res_id, in->vc[i], in->dt[i]);
			return -EINVAL;
		}
	}

	return 0;
}

static enum camss_hw_sync cam_isp_camss_sync(enum cam_isp_hw_sync_mode mode)
{
	switch (mode) {
	case CAM_ISP_HW_SYNC_MASTER:
		return CAMSS_HW_SYNC_MASTER;
	case CAM_ISP_HW_SYNC_SLAVE:
		return CAMSS_HW_SYNC_SLAVE;
	default:
		return CAMSS_HW_SYNC_NONE;
	}
}

static int cam_isp_camss_path_format(struct cam_isp_in_port_generic_info *in,
	unsigned int grp, bool pix, uint32_t out_format, bool unpack,
	struct cam_ife_csid_path_format *fmt)
{
	if (pix)
		return cam_ife_csid_get_format_ipp_ppp(in->format[grp], fmt);

	return cam_ife_csid_get_format_rdi(in->format[grp], out_format, fmt,
		true, unpack);
}

/* Mirrors cam_ife_csid_ver2_decode_format1_validate() */
static int cam_isp_camss_multi_vcdt(struct cam_isp_camss_hw *hw,
	struct camss_hw_path_cfg *cfg, struct cam_isp_in_port_generic_info *in,
	uint32_t res_id, uint8_t decode_format1)
{
	if ((cfg->decode_format == CAM_ISP_CAMSS_DECODE_PAYLOAD ||
	     decode_format1 == CAM_ISP_CAMSS_DECODE_PAYLOAD ||
	     (in->vc[0] == in->vc[1] && in->dt[0] == in->dt[1])) &&
	    cfg->decode_format != decode_format1) {
		CAM_ERR(CAM_ISP,
			"CSID[%u] path %u vc %u vc1 %u dt 0x%x dt1 0x%x decode 0x%x decode1 0x%x mismatch",
			hw->csid_intf.hw_idx, res_id, in->vc[0], in->vc[1],
			in->dt[0], in->dt[1], cfg->decode_format,
			decode_format1);
		return -EINVAL;
	}

	cfg->multi_vcdt = true;
	cfg->vc1 = in->vc[1];
	cfg->dt1 = in->dt[1];
	cfg->decode_format1 = decode_format1;

	return 0;
}

/* Mirrors cam_ife_csid_hw_ver2_config_path_data() and hw_cfg() */
static int cam_isp_camss_path_fill(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_path *path,
	struct cam_csid_hw_reserve_resource_args *args, bool *unpack)
{
	struct cam_isp_in_port_generic_info *in = args->in_port;
	struct camss_hw_path_cfg *cfg = &path->cfg;
	struct cam_ife_csid_path_format fmt;
	uint32_t out_format, epoch;
	bool ipp = args->res_id == CAM_IFE_PIX_PATH_RES_IPP;
	bool ppp = args->res_id == CAM_IFE_PIX_PATH_RES_PPP;
	int rc;

	if (args->is_offline) {
		memset(cfg, 0, sizeof(*cfg));
		cfg->offline = true;
		*unpack = false;
		path->start_line = 0;
		path->end_line = 0;
		path->binned = false;
		path->unpack_msb = false;
		path->handle_camif_irq = args->handle_camif_irq;
		path->sec_evt = args->sec_evt_config.en_secondary_evt ?
			args->sec_evt_config.evt_type : 0;
		atomic_set(&path->out_of_sync_cnt, 0);
		return 0;
	}

	if (args->out_port)
		out_format = args->out_port->format;
	else if (args->res_id == CAM_IFE_PIX_PATH_RES_RDI_0)
		out_format = CAM_FORMAT_PLAIN16_16;
	else
		out_format = CAM_FORMAT_BASE;

	*unpack = !ipp && !ppp &&
		cam_isp_camss_need_unpack(hw, args->res_id, out_format);
	rc = cam_isp_camss_path_format(in, CAM_IFE_CSID_MULTI_VC_DT_GRP_0,
		ipp || ppp, out_format, *unpack, &fmt);
	if (rc)
		return rc;

	memset(cfg, 0, sizeof(*cfg));
	cfg->vc = in->vc[0];
	cfg->dt = in->dt[0];
	cfg->decode_format = fmt.decode_fmt;

	if (in->num_valid_vc_dt > CAM_IFE_CSID_MULTI_VC_DT_GRP_1) {
		struct cam_ife_csid_path_format fmt1;

		rc = cam_isp_camss_path_format(in, CAM_IFE_CSID_MULTI_VC_DT_GRP_1,
			ipp || ppp, out_format, *unpack, &fmt1);
		if (rc)
			return rc;

		rc = cam_isp_camss_multi_vcdt(hw, cfg, in, args->res_id,
			fmt1.decode_fmt);
		if (rc)
			return rc;
	}
	cfg->crop = args->crop_enable;
	cfg->drop = args->drop_enable;
	if (ipp) {
		cfg->sync = cam_isp_camss_sync(args->sync_mode);
		cfg->bin_h = hw->binning && in->horizontal_bin;
		cfg->bin_v = hw->binning && in->vertical_bin;
		cfg->bin_qcfa = hw->binning && in->qcfa_bin;
	} else if (ppp) {
		cfg->bin_h = hw->binning && in->horizontal_bin;
	} else {
		cfg->plain_format = fmt.plain_fmt;
		cfg->packing_mipi = fmt.packing_fmt;
		cfg->plain_align = *unpack && fmt.plain_fmt;
		cfg->pix_store = !hw->lite &&
			args->res_id == CAM_IFE_PIX_PATH_RES_RDI_0;
	}

	path->start_line = in->line_start;
	path->end_line = in->line_stop;
	path->binned = in->horizontal_bin || in->qcfa_bin;
	path->unpack_msb = *unpack;
	path->handle_camif_irq = args->handle_camif_irq;
	path->sec_evt = !ipp && !ppp && args->sec_evt_config.en_secondary_evt ?
		args->sec_evt_config.evt_type : 0;
	atomic_set(&path->out_of_sync_cnt, 0);
	cfg->shdr = args->sfe_inline_shdr;

	epoch = (path->end_line - path->start_line) *
		CAM_ISP_CAMSS_EPOCH_FACTOR / 100;
	if (epoch > path->end_line)
		epoch = path->end_line;
	if (path->binned)
		epoch >>= 1;
	if (!ppp)
		cfg->epoch_line = epoch;

	if (!hw->rx_cnt) {
		memset(&hw->rx, 0, sizeof(hw->rx));
		hw->rx.tpg = cam_isp_camss_in_tpg(in->res_type);
		hw->rx.phy = hw->rx.tpg ?
			in->res_type - CAM_ISP_IFE_IN_RES_CPHY_TPG_0 :
			(in->res_type & 0xFF) - 1;
		hw->rx.lanes = in->lane_num;
		hw->rx.lane_cfg = in->lane_cfg;
		hw->rx.cphy = in->lane_type == CAM_ISP_LANE_TYPE_CPHY;
		hw->rx.epd = !!in->epd_supported;
		hw->rx.dyn_switch = !!in->dynamic_sensor_switch_en;
	}

	return 0;
}

static int cam_isp_camss_csid_reserve(void *hw_priv,
	void *reserve_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_csid_hw_reserve_resource_args *args = reserve_args;
	struct cam_isp_camss_path *path;
	struct camss_hw_pipe *pipe;
	enum camss_hw_path p;
	unsigned long flags;
	bool unpack;
	int rc;

	if (!hw->bound)
		return -ENODEV;

	if (arg_size != sizeof(*args))
		return -EINVAL;

	rc = cam_isp_camss_check_reserve(hw, args);
	if (rc)
		return rc;

	/* The hw manager probes each CSID in turn and moves on at -EBUSY */
	p = cam_isp_camss_res_path(hw, args->res_id);
	if (test_bit(p, &hw->path_mask)) {
		CAM_DBG(CAM_ISP, "CSID[%u] path %u already reserved",
			hw->csid_intf.hw_idx, args->res_id);
		return -EBUSY;
	}

	if (hw->path_mask && hw->csid_event_cb_priv != args->cb_priv)
		return -EBUSY;

	path = &hw->paths[p];
	rc = cam_isp_camss_path_fill(hw, path, args, &unpack);
	if (rc)
		return rc;

	rc = cam_ife_csid_cid_reserve(hw->cid_data, &path->cid,
		hw->csid_intf.hw_idx, args);
	if (rc)
		return rc;
	path->cfg.cid = path->cid;

	if (hw->cid_data[path->cid].num_vc_dt != args->in_port->num_valid_vc_dt) {
		CAM_ERR(CAM_ISP, "CSID[%u] path %u shares cid %u across %u and %u VC/DT pairs",
			hw->csid_intf.hw_idx, args->res_id, path->cid,
			hw->cid_data[path->cid].num_vc_dt,
			args->in_port->num_valid_vc_dt);
		cam_ife_csid_cid_release(&hw->cid_data[path->cid],
			hw->csid_intf.hw_idx, path->cid);
		return -EINVAL;
	}

	if (!hw->pipe) {
		pipe = camss_hw_claim(hw->camss, hw->csid_intf.hw_idx,
			&cam_isp_camss_ops, hw);
		if (IS_ERR(pipe)) {
			rc = PTR_ERR(pipe);
			cam_ife_csid_cid_release(&hw->cid_data[path->cid],
				hw->csid_intf.hw_idx, path->cid);
			if (rc != -EBUSY)
				CAM_ERR(CAM_ISP, "CSID[%u] claim failed rc %d",
					hw->csid_intf.hw_idx, rc);
			return rc;
		}

		cam_isp_camss_evt_reset(hw);
		spin_lock_irqsave(&hw->lock, flags);
		hw->pipe = pipe;
		hw->tasklet = args->tasklet;
		hw->csid_event_cb = args->event_cb;
		hw->csid_event_cb_priv = args->cb_priv;
		spin_unlock_irqrestore(&hw->lock, flags);
	}

	hw->rx_cnt++;
	hw->sfe_ctx |= args->sfe_en;
	hw->offline |= args->is_offline;
	set_bit(p, &hw->path_mask);
	path->node.cdm_ops = args->cdm_ops;
	cam_isp_camss_set_state(hw, &path->node,
		CAM_ISP_RESOURCE_STATE_RESERVED);

	args->node_res = &path->node;
	args->use_wm_pack = unpack;
	args->need_top_cfg = !hw->lite;
	args->buf_done_controller = hw->sfe_done_ctrl;

	CAM_DBG(CAM_ISP,
		"CSID[%u] path %u vc %u dt 0x%x cid %u decode 0x%x plain %u pack %u unpack %u multi %u vc1 %u dt1 0x%x decode1 0x%x",
		hw->csid_intf.hw_idx, args->res_id, path->cfg.vc, path->cfg.dt,
		path->cid, path->cfg.decode_format, path->cfg.plain_format,
		path->cfg.packing_mipi, unpack, path->cfg.multi_vcdt,
		path->cfg.vc1, path->cfg.dt1, path->cfg.decode_format1);

	return 0;
}

static void cam_isp_camss_discard_reset(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_path *path)
{
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	if (path->discarding)
		hw->discard_cnt--;
	path->discarding = false;
	path->skip_discard = false;
	path->discard_frames = 0;
	path->sof_cnt = 0;
	atomic_set(&path->out_of_sync_cnt, 0);
	spin_unlock_irqrestore(&hw->lock, flags);
}

static int cam_isp_camss_csid_release(void *hw_priv,
	void *release_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_isp_camss_path *path;
	struct camss_hw_pipe *pipe;
	unsigned long flags;
	enum camss_hw_path idx;

	path = cam_isp_camss_to_path(hw, release_args);
	if (!path)
		return -EINVAL;

	idx = cam_isp_camss_path_id(hw, path);
	if (!test_bit(idx, &hw->path_mask))
		return -EINVAL;

	cam_isp_camss_set_state(hw, &path->node,
		CAM_ISP_RESOURCE_STATE_AVAILABLE);
	cam_isp_camss_discard_reset(hw, path);
	clear_bit(idx, &hw->path_mask);
	path->node.cdm_ops = NULL;
	path->node.is_rdi_primary_res = false;
	hw->sync = CAMSS_HW_SYNC_NONE;
	cam_ife_csid_cid_release(&hw->cid_data[path->cid],
		hw->csid_intf.hw_idx, path->cid);
	hw->rx_cnt--;

	if (hw->path_mask)
		return 0;

	spin_lock_irqsave(&hw->lock, flags);
	pipe = hw->pipe;
	hw->pipe = NULL;
	hw->tasklet = NULL;
	hw->csid_event_cb = NULL;
	hw->csid_event_cb_priv = NULL;
	spin_unlock_irqrestore(&hw->lock, flags);

	if (pipe)
		camss_hw_release(pipe);

	hw->rx_enabled = false;
	WRITE_ONCE(hw->bus_err_on, false);
	hw->sfe_ctx = false;
	hw->offline = false;
	hw->sfe = -1;
	hw->mup = false;

	return 0;
}

/*
 * Mirrors cam_ife_csid_ver2_program_ipp_path(), program_ppp_path() and
 * program_rdi_path(). The IPP reports the frame events of a pixel context,
 * only from the master of a dual pair. The slave neither latches its own
 * register update nor resumes, the master drives both. The PPP reports
 * errors only.
 */
static void cam_isp_camss_path_events(struct cam_isp_camss_path *path,
	enum camss_hw_path p)
{
	bool primary;

	if (p == CAMSS_HW_PATH_IPP)
		primary = path->cfg.sync != CAMSS_HW_SYNC_SLAVE;
	else if (p == CAMSS_HW_PATH_PPP)
		primary = false;
	else
		primary = path->node.is_rdi_primary_res;

	path->cfg.events = 0;
	path->forward_sof = false;
	if (primary) {
		path->cfg.events |= CAMSS_HW_EV_RUP;
		if (path->handle_camif_irq) {
			path->cfg.events |= CAMSS_HW_EV_SOF | CAMSS_HW_EV_EOF;
			if (p == CAMSS_HW_PATH_IPP)
				path->cfg.events |= CAMSS_HW_EV_EPOCH;
			path->forward_sof = true;
		}
	}
	if (path->discarding)
		path->cfg.events |= CAMSS_HW_EV_INPUT_SOF;
	if (path->sec_evt & CAM_IFE_CSID_EVT_SOF)
		path->cfg.events |= CAMSS_HW_EV_SOF;
	if (path->sec_evt & CAM_IFE_CSID_EVT_EPOCH)
		path->cfg.events |= CAMSS_HW_EV_EPOCH;
}

/* Mirrors cam_ife_csid_ver2_enable_path() */
static int cam_isp_camss_path_resume(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_path *path, bool global)
{
	enum camss_hw_path p = cam_isp_camss_path_id(hw, path);

	if (path->cfg.sync == CAMSS_HW_SYNC_SLAVE || path->cfg.offline)
		return 0;

	if (path->discarding) {
		CAM_DBG(CAM_ISP, "CSID[%u] %s discards %u frames",
			hw->csid_intf.hw_idx, path->node.res_name,
			path->discard_frames);
		return 0;
	}

	return global ? camss_hw_path_resume_global(hw->pipe, p) :
		camss_hw_path_resume(hw->pipe, p);
}

/* Mirrors cam_ife_csid_ver2_start() */
static int cam_isp_camss_csid_start(void *hw_priv, void *start_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_csid_hw_start_args *args = start_args;
	struct cam_isp_camss_path *path, *rdi0 = NULL;
	struct camss_hw_pipe *pipe = hw->pipe;
	unsigned long rup_paths = 0;
	enum camss_hw_path p;
	bool global;
	uint32_t i;
	int rc;

	if (arg_size != sizeof(*args) || !args->num_res || !pipe)
		return -EINVAL;

	if (hw->sfe >= 0) {
		rc = camss_hw_sfe_done_enable(pipe,
			GENMASK(CAMSS_HW_SFE_DONE_NUM - 1, 0));
		if (rc)
			return rc;
	}

	/* cam_ife_csid_ver2_program_top() pairs the CSIDs at every init_hw */
	if (!hw->lite) {
		rc = camss_hw_csid_dual(pipe, hw->sync, hw->dual_core);
		if (rc) {
			CAM_ERR(CAM_ISP, "CSID[%u] dual sync %u with %u failed rc %d",
				hw->csid_intf.hw_idx, hw->sync, hw->dual_core, rc);
			return rc;
		}
	}

	for (i = 0; i < args->num_res; i++) {
		path = cam_isp_camss_to_path(hw, args->node_res[i]);
		if (!path)
			return -EINVAL;

		p = cam_isp_camss_path_id(hw, path);
		cam_isp_camss_path_events(path, p);

		path->cfg.lcr = hw->lcr && !path->cfg.offline &&
			(p == CAMSS_HW_PATH_RDI0 || p == CAMSS_HW_PATH_PPP);
		if (hw->lcr && p == CAMSS_HW_PATH_PPP) {
			path->cfg.crop = true;
			path->cfg.drop = true;
		}

		rc = camss_hw_path_config(pipe, p, &path->cfg);
		if (rc) {
			CAM_ERR(CAM_ISP, "CSID[%u] %s config failed rc %d",
				hw->csid_intf.hw_idx, path->node.res_name, rc);
			return rc;
		}

		if (path->cfg.sync != CAMSS_HW_SYNC_SLAVE)
			set_bit(p, &rup_paths);
		cam_isp_camss_set_state(hw, &path->node,
			CAM_ISP_RESOURCE_STATE_STREAMING);
	}

	if (!args->is_internal_start && rup_paths)
		camss_hw_rup(pipe, rup_paths, hw->mup);

	if (!hw->rx_enabled && !hw->offline) {
		hw->rx.vc_full_width =
			cam_ife_csid_is_vc_full_width(hw->cid_data) == 1;
		rc = camss_hw_csid_rx(pipe, &hw->rx);
		if (rc) {
			CAM_ERR(CAM_ISP, "CSID[%u] rx config failed rc %d",
				hw->csid_intf.hw_idx, rc);
			return rc;
		}

		hw->rx_enabled = true;
		hw->rx_err_reported = false;
	}

	/*
	 * With RDI LCR the RDI0 master resumes last, and a single CSID starts
	 * all its paths on one global command
	 */
	global = hw->lcr && hw->sync == CAMSS_HW_SYNC_NONE;
	for (i = 0; i < args->num_res; i++) {
		path = cam_isp_camss_to_path(hw, args->node_res[i]);
		if (hw->lcr &&
		    cam_isp_camss_path_id(hw, path) == CAMSS_HW_PATH_RDI0) {
			rdi0 = path;
			continue;
		}

		rc = cam_isp_camss_path_resume(hw, path, global);
		if (rc)
			return rc;
	}

	if (rdi0) {
		rc = cam_isp_camss_path_resume(hw, rdi0, global);
		if (rc)
			return rc;
	}

	if (global)
		camss_hw_csid_global_start(pipe);

	return 0;
}

static int cam_isp_camss_csid_stop(void *hw_priv, void *stop_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_csid_hw_stop_args *args = stop_args;
	struct cam_isp_camss_path *path;
	uint32_t i;
	int rc = 0;

	if (arg_size != sizeof(*args) || !args->num_res)
		return -EINVAL;

	for (i = 0; i < args->num_res; i++) {
		path = cam_isp_camss_to_path(hw, args->node_res[i]);
		if (!path)
			continue;

		cam_isp_camss_set_state(hw, &path->node,
			CAM_ISP_RESOURCE_STATE_RESERVED);
		cam_isp_camss_discard_reset(hw, path);
	}

	/* Resets every configured path of the pipe, as the CSID path reset does */
	if (hw->pipe)
		rc = camss_hw_csid_stop(hw->pipe);

	hw->rx_enabled = false;
	hw->lcr = false;
	hw->lcr_rdis = 0;

	return rc;
}

static int cam_isp_camss_csid_reset(void *hw_priv, void *reset_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_csid_reset_cfg_args *args = reset_args;

	if (arg_size != sizeof(*args))
		return -EINVAL;

	if (args->reset_type != CAM_IFE_CSID_RESET_PATH)
		return -EOPNOTSUPP;

	if (!hw->pipe)
		return 0;

	return camss_hw_csid_stop(hw->pipe);
}

static int cam_isp_camss_csid_reg_update(struct cam_isp_camss_hw *hw,
	struct cam_isp_csid_reg_update_args *rup_args)
{
	struct cam_cdm_utils_ops *cdm_util_ops;
	struct camss_hw_pipe *pipe = hw->pipe;
	struct cam_isp_camss_path *path;
	unsigned long paths = 0;
	struct camss_hw_reg reg;
	uint32_t size;
	int i;

	if (!pipe || !rup_args->num_res)
		return -EINVAL;

	for (i = 0; i < rup_args->num_res; i++) {
		path = cam_isp_camss_to_path(hw, rup_args->res[i]);
		if (path)
			set_bit(cam_isp_camss_path_id(hw, path), &paths);
	}

	if (rup_args->mup_en)
		hw->mup = rup_args->mup_val;

	/* Outside a request the last MUP applied by CDM stays in effect */
	if (rup_args->reg_write) {
		camss_hw_rup(pipe, paths, rup_args->last_applied_mup);
		return 0;
	}

	cdm_util_ops = rup_args->res[0]->cdm_ops;
	if (!cdm_util_ops)
		return -EINVAL;

	size = cdm_util_ops->cdm_required_size_reg_random(1);
	if ((size * 4) > rup_args->cmd.size) {
		CAM_ERR(CAM_ISP, "CSID[%u] rup cmd buf too small",
			hw->csid_intf.hw_idx);
		return -ENOMEM;
	}

	reg = camss_hw_rup_reg(pipe, paths, hw->mup);
	cdm_util_ops->cdm_write_regrandom(rup_args->cmd.cmd_buf_addr, 1,
		(uint32_t *)&reg);
	rup_args->cmd.used_bytes = size * 4;

	return 0;
}

static int cam_isp_camss_init_config(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_init_config_update *init_cfg = cmd_args;
	struct cam_isp_camss_path *path;
	uint32_t epoch;

	if (arg_size != sizeof(*init_cfg))
		return -EINVAL;

	path = cam_isp_camss_to_path(hw, init_cfg->node_res);
	if (!path || !path->handle_camif_irq ||
	    cam_isp_camss_path_id(hw, path) == CAMSS_HW_PATH_PPP)
		return 0;

	epoch = (path->end_line - path->start_line) *
		init_cfg->init_config->epoch_cfg.epoch_factor / 100;
	if (epoch > path->end_line)
		epoch = path->end_line;
	if (path->binned)
		epoch >>= 1;
	path->cfg.epoch_line = epoch;

	return 0;
}

static int cam_isp_camss_get_base(struct cam_isp_camss_hw *hw,
	struct cam_hw_soc_info *soc_info, void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct cam_cdm_utils_ops *cdm_util_ops;
	uint32_t size;

	if (arg_size != sizeof(*args) || !args->res || !args->res->cdm_ops)
		return -EINVAL;

	if (args->cdm_id != CAM_CDM_RT) {
		CAM_ERR(CAM_ISP, "CAMSS[%u] change base on cdm %u, only the RT-CDM is supported",
			hw->csid_intf.hw_idx, args->cdm_id);
		return -EINVAL;
	}

	cdm_util_ops = args->res->cdm_ops;
	size = cdm_util_ops->cdm_required_size_changebase();
	if ((size * 4) > args->cmd.size) {
		CAM_ERR(CAM_ISP, "CAMSS[%u] change base cmd buf too small",
			hw->csid_intf.hw_idx);
		return -ENOMEM;
	}

	cdm_util_ops->cdm_write_changebase(args->cmd.cmd_buf_addr,
		soc_info->reg_map[0].mem_cam_base);
	args->cmd.used_bytes = size * 4;

	return 0;
}

/* Mirrors cam_ife_csid_ver2_init_hw() and cam_ife_csid_enable_soc_resources() */
static int cam_isp_camss_csid_init(void *hw_priv, void *init_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;
	struct cam_ahb_vote ahb_vote;
	struct cam_axi_vote axi_vote = {0};
	unsigned long applied;
	int rc;

	if (hw->csid_open_cnt++)
		return 0;

	ahb_vote.type = CAM_VOTE_ABSOLUTE;
	ahb_vote.vote.level = CAM_LOWSVS_D1_VOTE;
	axi_vote.num_paths = 1;
	axi_vote.axi_path[0].path_data_type = CAM_AXI_PATH_DATA_ALL;
	axi_vote.axi_path[0].transac_type = CAM_AXI_TRANSACTION_WRITE;
	axi_vote.axi_path[0].camnoc_bw = CAM_CPAS_DEFAULT_AXI_BW;
	axi_vote.axi_path[0].mnoc_ab_bw = CAM_CPAS_DEFAULT_AXI_BW;
	axi_vote.axi_path[0].mnoc_ib_bw = CAM_CPAS_DEFAULT_AXI_BW;

	rc = cam_cpas_start(hw->csid_cpas_handle, &ahb_vote, &axi_vote);
	if (rc) {
		CAM_ERR(CAM_ISP, "CSID[%u] CPAS start failed rc %d",
			hw->csid_intf.hw_idx, rc);
		hw->csid_open_cnt--;
		return rc;
	}

	if (!hw->csid_clk_rate || !hw->pipe)
		return 0;

	rc = camss_hw_set_clk_rate(hw->pipe, CAMSS_HW_CSID, hw->csid_clk_rate,
		&applied);
	if (rc) {
		CAM_ERR(CAM_ISP, "CSID[%u] clk rate %llu failed rc %d",
			hw->csid_intf.hw_idx, hw->csid_clk_rate, rc);
		cam_cpas_stop(hw->csid_cpas_handle);
		hw->csid_open_cnt--;
		return rc;
	}

	CAM_DBG(CAM_ISP, "CSID[%u] clk rate %llu applied %lu",
		hw->csid_intf.hw_idx, hw->csid_clk_rate, applied);

	return 0;
}

static int cam_isp_camss_csid_deinit(void *hw_priv, void *deinit_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;

	if (!hw->csid_open_cnt || --hw->csid_open_cnt)
		return 0;

	hw->lcr = false;
	hw->lcr_rdis = 0;

	return cam_cpas_stop(hw->csid_cpas_handle);
}

/*
 * Mirrors cam_ife_csid_ver2_get_time_stamp(). CAMSS hands out the SOF
 * event time already converted from QTimer ticks to nanoseconds.
 */
static int cam_isp_camss_get_time_stamp(struct cam_isp_camss_hw *hw,
	struct cam_csid_get_time_stamp_args *args)
{
	struct camss_hw_pipe *pipe = hw->pipe;
	struct cam_isp_camss_path *path;
	enum camss_hw_path p;
	struct timespec64 ts;
	int rc;

	path = cam_isp_camss_to_path(hw, args->node_res);
	if (!path || !pipe)
		return -EINVAL;

	p = cam_isp_camss_path_id(hw, path);

	if (args->get_prev_timestamp) {
		rc = camss_hw_path_sof_ts(pipe, p, true,
			&args->prev_time_stamp_val);
		if (rc)
			return rc;
	}

	if (args->get_curr_timestamp) {
		rc = camss_hw_path_sof_ts(pipe, p, false, &args->time_stamp_val);
		if (rc)
			return rc;
	}

	if (!cam_isp_camss_qtime_to_boottime) {
		if (args->raw_boot_time)
			ts = *args->raw_boot_time;
		else
			ktime_get_boottime_ts64(&ts);
		cam_isp_camss_qtime_to_boottime = timespec64_to_ns(&ts) -
			(int64_t)args->time_stamp_val;
	}

	args->boot_timestamp = args->time_stamp_val +
		cam_isp_camss_qtime_to_boottime;

	return 0;
}

/* Mirrors cam_ife_csid_ver2_set_discard_frame_cfg() */
static int cam_isp_camss_discard_cfg(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_discard_init_frame_args *args)
{
	struct cam_isp_camss_path *path;
	unsigned long flags;

	if (args->num_frames == 0xffffffff) {
		CAM_ERR(CAM_ISP, "CSID[%u] invalid discard count 0x%x",
			hw->csid_intf.hw_idx, args->num_frames);
		return -EINVAL;
	}

	if (!args->num_frames)
		return 0;

	path = cam_isp_camss_to_path(hw, args->res);
	if (!path)
		return -EINVAL;

	if (path->cfg.sync == CAMSS_HW_SYNC_SLAVE)
		return 0;

	spin_lock_irqsave(&hw->lock, flags);
	if (path->node.res_state == CAM_ISP_RESOURCE_STATE_RESERVED &&
	    !path->discarding && !path->skip_discard) {
		path->discarding = true;
		path->sof_cnt = 0;
		path->discard_frames = args->num_frames;
		hw->discard_cnt++;
	}
	spin_unlock_irqrestore(&hw->lock, flags);

	return 0;
}

/* Mirrors cam_ife_csid_ver2_set_dynamic_switch_config() */
static int cam_isp_camss_dynamic_switch(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_mode_switch_update_args *args)
{
	struct cam_ife_csid_discard_frame_cfg_update *exp = &args->exp_update_args;
	struct cam_isp_camss_path *path;
	unsigned long flags;
	unsigned int i;

	if (args->mup_args.use_mup)
		hw->mup = args->mup_args.mup_val;

	if (!exp->reset_discard_cfg)
		return 0;

	spin_lock_irqsave(&hw->lock, flags);
	for (i = exp->num_exposures; i < CAM_ISP_CAMSS_RDI_UNPACK_MAX; i++) {
		if (!test_bit(CAMSS_HW_PATH_RDI0 + i, &hw->path_mask))
			continue;

		path = &hw->paths[CAMSS_HW_PATH_RDI0 + i];
		if (path->node.res_state != CAM_ISP_RESOURCE_STATE_RESERVED)
			continue;

		path->skip_discard = true;
		if (path->discarding) {
			path->discarding = false;
			path->discard_frames = 0;
			hw->discard_cnt--;
		}
	}
	spin_unlock_irqrestore(&hw->lock, flags);

	return 0;
}

static int cam_isp_camss_out_of_sync_reset(struct cam_isp_camss_hw *hw,
	struct cam_csid_reset_out_of_sync_count_args *args)
{
	struct cam_isp_camss_path *path = cam_isp_camss_to_path(hw, args->node_res);

	if (!path)
		return -EINVAL;

	atomic_set(&path->out_of_sync_cnt, 0);

	return 0;
}

/* Mirrors cam_ife_csid_ver2_dual_sync_cfg() */
static int cam_isp_camss_dual_sync(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_dual_sync_args *args)
{
	if (hw->lite || args->dual_core_id >= CAM_ISP_CAMSS_NUM_FULL ||
	    args->dual_core_id == hw->csid_intf.hw_idx) {
		CAM_ERR(CAM_ISP, "CSID[%u] dual sync %u with %u invalid",
			hw->csid_intf.hw_idx, args->sync_mode, args->dual_core_id);
		return -EINVAL;
	}

	hw->sync = cam_isp_camss_sync(args->sync_mode);
	hw->dual_core = args->dual_core_id;

	return 0;
}

/*
 * Mirrors cam_ife_csid_ver2_rdi_lcr_cfg(). RDI0 of a full CSID feeds the
 * LCR input, or any sHDR RDI, and an SFE context routes it through the SFE.
 */
static int cam_isp_camss_csid_lcr(struct cam_isp_camss_hw *hw,
	struct cam_isp_resource_node *res)
{
	struct cam_isp_camss_path *path = cam_isp_camss_to_path(hw, res);
	enum camss_hw_path p = path ? cam_isp_camss_path_id(hw, path) :
		CAMSS_HW_PATH_NUM;

	if (!path || hw->lite || p < CAMSS_HW_PATH_RDI0 ||
	    p > CAMSS_HW_PATH_RDI2 ||
	    (p != CAMSS_HW_PATH_RDI0 && !path->cfg.shdr)) {
		CAM_ERR(CAM_ISP, "CSID[%u] LCR on path %d unsupported",
			hw->csid_intf.hw_idx, res ? (int)res->res_id : -1);
		return -EINVAL;
	}

	if (path->cfg.packing_mipi) {
		CAM_ERR(CAM_ISP, "CSID[%u] %s LCR unsupported for packed output",
			hw->csid_intf.hw_idx, res->res_name);
		return -EINVAL;
	}

	if (!path->unpack_msb)
		CAM_WARN(CAM_ISP, "CSID[%u] %s LCR input is in the LSB",
			hw->csid_intf.hw_idx, res->res_name);

	hw->lcr = true;
	if (hw->sfe_ctx)
		hw->lcr_rdis |= BIT(p - CAMSS_HW_PATH_RDI0);

	return 0;
}

/* Mirrors cam_ife_csid_ver2_top_cfg() and cam_ife_csid_ver2_program_top() */
static int cam_isp_camss_top_cfg(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_top_config_args *args)
{
	struct camss_hw_csid_route route = { .sfe = -1, .vfe_out = true };
	int rc;

	if (args->input_core_type != CAM_IFE_CSID_INPUT_CORE_IFE &&
	    args->input_core_type != CAM_IFE_CSID_INPUT_CORE_SFE_IFE) {
		CAM_ERR(CAM_ISP, "CSID[%u] top input %u sfe offline %u fs %u unsupported",
			hw->csid_intf.hw_idx, args->input_core_type,
			args->is_sfe_offline, args->is_sfe_fs);
		return -EOPNOTSUPP;
	}

	if (!hw->pipe)
		return -EINVAL;

	if (args->input_core_type == CAM_IFE_CSID_INPUT_CORE_SFE_IFE) {
		if (args->core_idx >= CAM_ISP_CAMSS_NUM_FULL) {
			CAM_ERR(CAM_ISP, "CSID[%u] SFE %u invalid",
				hw->csid_intf.hw_idx, args->core_idx);
			return -EINVAL;
		}
		if (args->is_sfe_offline &&
		    args->core_idx != hw->csid_intf.hw_idx) {
			CAM_ERR(CAM_ISP, "CSID[%u] offline SFE %u, the VFE follows the CSID",
				hw->csid_intf.hw_idx, args->core_idx);
			return -EINVAL;
		}
		route.sfe = args->core_idx;
		route.lcr_rdis = hw->lcr_rdis;
		route.sfe_offline = args->is_sfe_offline;
	} else if (args->is_sfe_offline) {
		CAM_ERR(CAM_ISP, "CSID[%u] SFE offline without an SFE",
			hw->csid_intf.hw_idx);
		return -EINVAL;
	}

	rc = camss_hw_csid_route(hw->pipe, &route);
	if (rc) {
		CAM_ERR(CAM_ISP, "CSID[%u] route to SFE %d failed rc %d",
			hw->csid_intf.hw_idx, route.sfe, rc);
		return rc;
	}

	hw->sfe = route.sfe;

	return 0;
}

/*
 * The CSID and VFE of a pipe share the CAMSS claim, so the VFE reads the
 * SOF timestamp of the path itself and no register address changes hands
 */
static int cam_isp_camss_csid_sof_ts_addr(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_ts_reg_addr *args)
{
	enum camss_hw_path p = cam_isp_camss_res_path(hw, args->res_id);

	if (!args->get_addr || p == CAMSS_HW_PATH_NUM ||
	    !test_bit(p, &hw->path_mask))
		return -EINVAL;

	args->curr0_ts_addr = NULL;
	args->curr1_ts_addr = NULL;

	return 0;
}

/* Mirrors cam_ife_csid_ver2_program_offline_go_cmd() */
static int cam_isp_camss_offline_go(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_offline_cmd_update_args *args, uint32_t arg_size)
{
	struct cam_cdm_utils_ops *cdm_util_ops;
	struct camss_hw_reg reg;
	uint32_t size;
	int rc;

	if (arg_size != sizeof(*args) || !args->res || !hw->pipe)
		return -EINVAL;

	cdm_util_ops = args->res->cdm_ops;
	if (!cdm_util_ops)
		return -EINVAL;

	size = cdm_util_ops->cdm_required_size_reg_random(1);
	if ((size * 4) > args->cmd.size) {
		CAM_ERR(CAM_ISP, "CSID[%u] offline cmd buf %u too small",
			hw->csid_intf.hw_idx, args->cmd.size);
		return -EINVAL;
	}

	rc = camss_hw_csid_offline_go_reg(hw->pipe, &reg);
	if (rc)
		return rc;

	cdm_util_ops->cdm_write_regrandom(args->cmd.cmd_buf_addr, 1,
		(uint32_t *)&reg);
	args->cmd.used_bytes = size * 4;

	return 0;
}

static int cam_isp_camss_csid_process_cmd(void *hw_priv,
	uint32_t cmd_type, void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = hw_priv;

	switch (cmd_type) {
	case CAM_ISP_HW_CMD_GET_CHANGE_BASE:
		return cam_isp_camss_get_base(hw, &hw->csid_soc_info,
			cmd_args, arg_size);
	case CAM_ISP_HW_CMD_GET_REG_UPDATE:
		return cam_isp_camss_csid_reg_update(hw,
			(struct cam_isp_csid_reg_update_args *)cmd_args);
	case CAM_ISP_HW_CMD_INIT_CONFIG_UPDATE:
		return cam_isp_camss_init_config(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_CSID_QCFA_SUPPORTED:
		CAM_ERR(CAM_ISP, "CSID[%u] QCFA binning update unsupported",
			hw->csid_intf.hw_idx);
		return -EINVAL;
	case CAM_ISP_HW_CMD_QUERY_REGSPACE_DATA:
		*((struct cam_hw_soc_info **)cmd_args) = &hw->csid_soc_info;
		return 0;
	case CAM_ISP_HW_CMD_CSID_CLOCK_UPDATE:
		hw->csid_clk_rate =
			((struct cam_ife_csid_clock_update_args *)cmd_args)->clk_rate;
		return 0;
	case CAM_IFE_CSID_CMD_GET_TIME_STAMP:
		return cam_isp_camss_get_time_stamp(hw, cmd_args);
	case CAM_IFE_CSID_SET_DUAL_SYNC_CONFIG:
		return cam_isp_camss_dual_sync(hw, cmd_args);
	case CAM_IFE_CSID_TOP_CONFIG:
		return cam_isp_camss_top_cfg(hw, cmd_args);
	case CAM_ISP_HW_CMD_RDI_LCR_CFG:
		return cam_isp_camss_csid_lcr(hw, cmd_args);
	case CAM_ISP_HW_CMD_CSID_DISCARD_INIT_FRAMES:
		return cam_isp_camss_discard_cfg(hw, cmd_args);
	case CAM_ISP_HW_CMD_GET_SET_PRIM_SOF_TS_ADDR:
		return cam_isp_camss_csid_sof_ts_addr(hw, cmd_args);
	case CAM_ISP_HW_CMD_CSID_DYNAMIC_SWITCH_UPDATE:
		return cam_isp_camss_dynamic_switch(hw, cmd_args);
	case CAM_IFE_CSID_PROGRAM_OFFLINE_CMD:
		return cam_isp_camss_offline_go(hw, cmd_args, arg_size);
	case CAM_IFE_CSID_RESET_OUT_OF_SYNC_CNT:
		return cam_isp_camss_out_of_sync_reset(hw, cmd_args);
	case CAM_ISP_HW_NOTIFY_OVERFLOW:
	case CAM_ISP_HW_CMD_DUMP_BUS_INFO:
	case CAM_ISP_HW_CMD_DUMP_IRQ_DESCRIPTION:
	case CAM_ISP_HW_CMD_IRQ_INJECTION:
		return 0;
	default:
		CAM_DBG(CAM_ISP, "CSID[%u] unhandled cmd %u",
			hw->csid_intf.hw_idx, cmd_type);
		return 0;
	}
}

static struct cam_hw_ops cam_isp_camss_csid_ops = {
	.get_hw_caps = cam_isp_camss_csid_get_caps,
	.init = cam_isp_camss_csid_init,
	.deinit = cam_isp_camss_csid_deinit,
	.reserve = cam_isp_camss_csid_reserve,
	.release = cam_isp_camss_csid_release,
	.start = cam_isp_camss_csid_start,
	.stop = cam_isp_camss_csid_stop,
	.reset = cam_isp_camss_csid_reset,
	.process_cmd = cam_isp_camss_csid_process_cmd,
};

/* Stock reads the version at init_hw(), after the hw manager has queried it */
static int cam_isp_camss_vfe_get_caps(void *hw_priv,
	void *get_hw_cap_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_vfe_hw_get_hw_cap *caps = get_hw_cap_args;

	memset(caps, 0, sizeof(*caps));
	caps->is_lite = hw->lite;

	return 0;
}

/* max_out_res of cam_vfe880.h and cam_vfe_lite88x.h */
static int cam_isp_camss_vfe_query_cap(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_cap *caps)
{
	caps->max_out_res_type = CAM_ISP_IFE_OUT_RES_BASE + (hw->lite ? 34 : 37);
	caps->num_perf_counters = hw->lite ? 0 : 2;
	caps->support_consumed_addr = true;

	return 0;
}

/* Mirrors cam_vfe_bus_ver3_get_packer_fmt() */
static enum cam_isp_camss_packer cam_isp_camss_packer(uint32_t format,
	unsigned int wm)
{
	switch (format) {
	case CAM_FORMAT_MIPI_RAW_6:
	case CAM_FORMAT_MIPI_RAW_16:
	case CAM_FORMAT_PLAIN16_8:
	case CAM_FORMAT_PLAIN128:
	case CAM_FORMAT_PD8:
		return CAM_ISP_CAMSS_PACKER_PLAIN_128;
	case CAM_FORMAT_MIPI_RAW_8:
	case CAM_FORMAT_PLAIN8:
		return CAM_ISP_CAMSS_PACKER_PLAIN_8;
	case CAM_FORMAT_MIPI_RAW_10:
		return CAM_ISP_CAMSS_PACKER_MIPI10;
	case CAM_FORMAT_MIPI_RAW_12:
		return CAM_ISP_CAMSS_PACKER_MIPI12;
	case CAM_FORMAT_MIPI_RAW_14:
		return CAM_ISP_CAMSS_PACKER_MIPI14;
	case CAM_FORMAT_MIPI_RAW_20:
		return CAM_ISP_CAMSS_PACKER_MIPI20;
	case CAM_FORMAT_NV21:
		if (wm == 1 || wm == 3 || wm == 5)
			return CAM_ISP_CAMSS_PACKER_PLAIN_8_LSB_MSB_10_ODD_EVEN;
		fallthrough;
	case CAM_FORMAT_NV12:
	case CAM_FORMAT_UBWC_NV12:
	case CAM_FORMAT_UBWC_NV12_4R:
	case CAM_FORMAT_Y_ONLY:
		return CAM_ISP_CAMSS_PACKER_PLAIN_8_LSB_MSB_10;
	case CAM_FORMAT_PLAIN16_10:
		return CAM_ISP_CAMSS_PACKER_PLAIN_16_10BPP;
	case CAM_FORMAT_PLAIN16_12:
		return CAM_ISP_CAMSS_PACKER_PLAIN_16_12BPP;
	case CAM_FORMAT_PLAIN16_14:
		return CAM_ISP_CAMSS_PACKER_PLAIN_16_14BPP;
	case CAM_FORMAT_PLAIN16_16:
		return CAM_ISP_CAMSS_PACKER_PLAIN_16_16BPP;
	case CAM_FORMAT_PLAIN32:
	case CAM_FORMAT_ARGB:
		return CAM_ISP_CAMSS_PACKER_PLAIN_32;
	case CAM_FORMAT_PLAIN32_20:
		return CAM_ISP_CAMSS_PACKER_PLAIN32_20BPP;
	case CAM_FORMAT_PLAIN64:
	case CAM_FORMAT_ARGB_16:
	case CAM_FORMAT_PD10:
		return CAM_ISP_CAMSS_PACKER_PLAIN_64;
	case CAM_FORMAT_UBWC_TP10:
	case CAM_FORMAT_TP10:
		return CAM_ISP_CAMSS_PACKER_TP_10;
	default:
		return CAM_ISP_CAMSS_PACKER_MAX;
	}
}

static void cam_isp_camss_line_mode(struct camss_hw_wm_cfg *cfg)
{
	cfg->mode = CAMSS_HW_WM_LINE;
	cfg->virtual_frame = false;
}

/* Mirrors cam_vfe_bus_ver3_config_rdi_wm() */
static int cam_isp_camss_rdi_cfg(struct cam_isp_camss_out *out)
{
	struct camss_hw_wm_cfg *cfg = &out->wm[0].cfg;
	bool line = out->wm_mode == CAMSS_HW_WM_LINE;

	cfg->packer = CAM_ISP_CAMSS_PACKER_PLAIN_128;

	if (out->wm_mode == CAMSS_HW_WM_FRAME) {
		cfg->width = CAM_ISP_CAMSS_RDI_FRAME_WIDTH;
		cfg->height = 0;
		cfg->stride = CAM_ISP_CAMSS_RDI_FRAME_STRIDE;
		cfg->mode = CAMSS_HW_WM_FRAME;
		cfg->virtual_frame = false;
	} else if (line) {
		cam_isp_camss_line_mode(cfg);
	} else {
		CAM_WARN(CAM_ISP, "VFE out 0x%x no index mode %u",
			out->node.res_id, out->wm_mode);
		return 0;
	}

	switch (out->format) {
	case CAM_FORMAT_MIPI_RAW_10:
		if (line)
			cfg->width = ALIGN((cfg->width * 5) / 4, 16) / 16;
		if (out->use_wm_pack) {
			cfg->packer = CAM_ISP_CAMSS_PACKER_MIPI10;
			if (line)
				cfg->width = ALIGN(out->acquired_width, 8);
		}
		break;
	case CAM_FORMAT_MIPI_RAW_6:
		if (line)
			cfg->width = ALIGN((cfg->width * 3) / 4, 16) / 16;
		break;
	case CAM_FORMAT_MIPI_RAW_8:
	case CAM_FORMAT_YUV422:
		if (line)
			cfg->width = ALIGN(cfg->width, 16) / 16;
		break;
	case CAM_FORMAT_MIPI_RAW_12:
		if (line)
			cfg->width = ALIGN((cfg->width * 3) / 2, 16) / 16;
		if (out->use_wm_pack) {
			cfg->packer = CAM_ISP_CAMSS_PACKER_MIPI12;
			if (line)
				cfg->width = ALIGN(out->acquired_width, 8);
		}
		break;
	case CAM_FORMAT_MIPI_RAW_14:
		if (line)
			cfg->width = ALIGN((cfg->width * 7) / 2, 16) / 16;
		if (out->use_wm_pack) {
			cfg->packer = CAM_ISP_CAMSS_PACKER_MIPI14;
			if (line)
				cfg->width = ALIGN(out->acquired_width, 8);
		}
		break;
	case CAM_FORMAT_MIPI_RAW_16:
		if (line)
			cfg->width = ALIGN(cfg->width * 2, 16) / 16;
		break;
	case CAM_FORMAT_MIPI_RAW_20:
		if (line)
			cfg->width = ALIGN((cfg->width * 5) / 2, 16) / 16;
		if (out->use_wm_pack)
			cfg->packer = CAM_ISP_CAMSS_PACKER_MIPI20;
		break;
	case CAM_FORMAT_PLAIN128:
		if (line)
			cfg->width = ALIGN(cfg->width * 16, 16) / 16;
		break;
	case CAM_FORMAT_PLAIN32_20:
		if (line)
			cfg->width = ALIGN(cfg->width * 4, 16) / 16;
		break;
	case CAM_FORMAT_PLAIN8:
		cam_isp_camss_line_mode(cfg);
		cfg->stride = cfg->width * 2;
		break;
	case CAM_FORMAT_PLAIN16_10:
	case CAM_FORMAT_PLAIN16_12:
	case CAM_FORMAT_PLAIN16_14:
	case CAM_FORMAT_PLAIN16_16:
		cfg->width = ALIGN(cfg->width * 2, 16) / 16;
		cam_isp_camss_line_mode(cfg);
		if (out->use_wm_pack) {
			cfg->packer = cam_isp_camss_packer(out->format,
				out->port->wm[0]) | BIT(CAM_ISP_CAMSS_PACK_ALIGN_SHIFT);
			if (line)
				cfg->width = ALIGN(out->acquired_width, 8);
		}
		break;
	case CAM_FORMAT_PLAIN64:
		cfg->width = ALIGN(cfg->width * 8, 16) / 16;
		cam_isp_camss_line_mode(cfg);
		break;
	case CAM_FORMAT_YUV422_10:
		if (line)
			cfg->width = ALIGN((cfg->width * 5) / 4, 16) / 16;
		break;
	default:
		CAM_ERR(CAM_ISP, "VFE out 0x%x RDI format %u unsupported",
			out->node.res_id, out->format);
		return -EINVAL;
	}

	return 0;
}

static void cam_isp_camss_vfe_cb(struct cam_isp_camss_hw *hw,
	struct cam_vfe_acquire_args *args)
{
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	hw->vfe_event_cb = args->event_cb;
	hw->vfe_event_cb_priv = args->priv;
	spin_unlock_irqrestore(&hw->lock, flags);
}

/* Mirrors cam_vfe_top_ver4_reserve() */
static int cam_isp_camss_vfe_in_reserve(struct cam_isp_camss_hw *hw,
	struct cam_vfe_acquire_args *args)
{
	struct cam_vfe_hw_vfe_in_acquire_args *acq = &args->vfe_in;
	struct cam_isp_in_port_generic_info *port = acq->in_port;
	struct cam_isp_camss_in *in;
	unsigned long flags;
	void *owner;

	in = cam_isp_camss_res_in(hw, acq->res_id);
	if (!in) {
		CAM_ERR(CAM_ISP, "VFE[%u] in %u unsupported",
			hw->csid_intf.hw_idx, acq->res_id);
		return -EINVAL;
	}

	if (in->node.res_state != CAM_ISP_RESOURCE_STATE_AVAILABLE)
		return -EBUSY;

	/*
	 * The VFE belongs to the context that claimed its CSID. The hw manager
	 * tries every VFE for the offline CAMIF, after the offline CSID.
	 */
	spin_lock_irqsave(&hw->lock, flags);
	owner = hw->pipe ? hw->csid_event_cb_priv : NULL;
	spin_unlock_irqrestore(&hw->lock, flags);
	if ((owner && owner != args->priv) || (acq->is_offline && !owner))
		return -EBUSY;

	if (acq->res_id == CAM_ISP_HW_VFE_IN_CAMIF) {
		if (!port)
			return -EINVAL;

		in->first_line = port->line_start;
		in->last_line = port->line_stop;
		in->binned = port->horizontal_bin || port->qcfa_bin ||
			port->sfe_binned_epoch_cfg;
		in->epoch_factor = 0;
		in->frame_irqs = acq->handle_camif_irq &&
			!(acq->is_dual && acq->sync_mode == CAM_ISP_HW_SYNC_SLAVE);
	}

	cam_isp_camss_vfe_cb(hw, args);
	in->node.cdm_ops = acq->cdm_ops;
	cam_isp_camss_set_state(hw, &in->node, CAM_ISP_RESOURCE_STATE_RESERVED);
	acq->rsrc_node = &in->node;

	return 0;
}

static struct cam_isp_camss_out *cam_isp_camss_res_out(
	struct cam_isp_camss_hw *hw, uint32_t res_type)
{
	int i;

	for (i = 0; i < hw->num_out; i++)
		if (hw->out[i].port->res_type == res_type)
			return &hw->out[i];

	return NULL;
}

static bool cam_isp_camss_is_rdi(uint32_t res_type)
{
	return res_type >= CAM_ISP_IFE_OUT_RES_RDI_0 &&
		res_type <= CAM_ISP_IFE_OUT_RES_RDI_3;
}

static void cam_isp_camss_frame_stats(struct camss_hw_wm_cfg *cfg)
{
	cfg->width = 0;
	cfg->height = 0;
	cfg->stride = 1;
	cfg->mode = CAMSS_HW_WM_FRAME;
}

/* Mirrors cam_vfe_bus_ver3_acquire_wm() for the pixel and statistics ports */
static int cam_isp_camss_pix_cfg(struct cam_isp_camss_out *out,
	unsigned int plane)
{
	struct camss_hw_wm_cfg *cfg = &out->wm[plane].cfg;
	uint32_t res = out->port->res_type;

	cfg->mode = CAMSS_HW_WM_LINE;

	switch (res) {
	case CAM_ISP_IFE_OUT_RES_RAW_DUMP:
		cfg->stride = cfg->width;
		cfg->packer |= BIT(CAM_ISP_CAMSS_PACK_ALIGN_SHIFT);
		break;
	case CAM_ISP_IFE_OUT_RES_FULL:
	case CAM_ISP_IFE_OUT_RES_FD:
	case CAM_ISP_IFE_OUT_RES_FULL_DISP:
		switch (out->format) {
		case CAM_FORMAT_UBWC_NV12_4R:
		case CAM_FORMAT_UBWC_NV12:
		case CAM_FORMAT_UBWC_TP10:
			cfg->ubwc = true;
			break;
		case CAM_FORMAT_NV21:
		case CAM_FORMAT_NV12:
		case CAM_FORMAT_Y_ONLY:
		case CAM_FORMAT_TP10:
		case CAM_FORMAT_PLAIN16_10:
			break;
		default:
			goto err_format;
		}
		if (plane)
			cfg->height /= 2;
		break;
	case CAM_ISP_IFE_OUT_RES_STATS_CAF:
		cfg->mode = CAMSS_HW_WM_FRAME;
		break;
	case CAM_ISP_IFE_OUT_RES_STATS_TL_BG:
	case CAM_ISP_IFE_OUT_RES_STATS_AWB_BG:
	case CAM_ISP_IFE_OUT_RES_STATS_BHIST:
	case CAM_ISP_IFE_OUT_RES_STATS_IHIST:
	case CAM_ISP_IFE_OUT_RES_STATS_BAYER_RS:
	case CAM_ISP_IFE_OUT_RES_2PD:
	case CAM_ISP_IFE_OUT_RES_STATS_AEC_BE:
	case CAM_ISP_IFE_OUT_RES_STATS_GTM_BHIST:
		cam_isp_camss_frame_stats(cfg);
		break;
	case CAM_ISP_IFE_OUT_RES_DS4:
	case CAM_ISP_IFE_OUT_RES_DS16:
	case CAM_ISP_IFE_OUT_RES_DS4_DISP:
	case CAM_ISP_IFE_OUT_RES_DS16_DISP:
		cfg->width /= 2;
		cfg->height /= 2;
		break;
	case CAM_ISP_IFE_OUT_RES_AWB_BFW:
	case CAM_ISP_IFE_OUT_RES_STATS_ALSC:
		if (out->format != CAM_FORMAT_PLAIN64)
			goto err_format;
		cam_isp_camss_frame_stats(cfg);
		break;
	case CAM_ISP_IFE_OUT_RES_PREPROCESS_2PD:
		if (out->format != CAM_FORMAT_PLAIN16_16)
			goto err_format;
		cfg->stride = ALIGN(cfg->width * 2, 8);
		break;
	case CAM_ISP_IFE_OUT_RES_LTM_STATS:
		if (out->format != CAM_FORMAT_PLAIN32)
			goto err_format;
		cfg->stride = ALIGN(cfg->width * 4, 16);
		break;
	case CAM_ISP_IFE_OUT_RES_PDAF_PARSED_DATA:
		if (out->format != CAM_FORMAT_PLAIN16_16)
			goto err_format;
		cfg->stride = ALIGN(cfg->width * 2, 8);
		cfg->packer |= BIT(CAM_ISP_CAMSS_PACK_ALIGN_SHIFT);
		break;
	default:
		CAM_ERR(CAM_ISP, "VFE out 0x%x unsupported", res);
		return -EINVAL;
	}

	return 0;

err_format:
	CAM_ERR(CAM_ISP, "VFE out 0x%x format %u unsupported", res, out->format);
	return -EINVAL;
}

static int cam_isp_camss_vfe_out_reserve(struct cam_isp_camss_hw *hw,
	struct cam_vfe_acquire_args *args)
{
	struct cam_vfe_hw_vfe_out_acquire_args *acq = &args->vfe_out;
	struct cam_isp_out_port_generic_info *info = acq->out_port_info;
	struct cam_isp_camss_out *out;
	unsigned long flags;
	unsigned int i;
	void *owner;
	int rc;

	if (!info)
		return -EINVAL;

	out = cam_isp_camss_res_out(hw, info->res_type);
	if (!out || (acq->is_dual && hw->lite) ||
	    info->secure_mode != CAM_SECURE_MODE_NON_SECURE) {
		CAM_ERR(CAM_ISP, "VFE[%u] out 0x%x dual %u secure %u unsupported",
			hw->csid_intf.hw_idx, info->res_type, acq->is_dual,
			info->secure_mode);
		return -EINVAL;
	}

	if (out->node.res_state != CAM_ISP_RESOURCE_STATE_AVAILABLE)
		return -EBUSY;

	spin_lock_irqsave(&hw->lock, flags);
	owner = hw->pipe ? hw->csid_event_cb_priv : NULL;
	spin_unlock_irqrestore(&hw->lock, flags);
	if (owner && owner != args->priv)
		return -EBUSY;

	out->format = info->format;
	out->acquired_width = info->width;
	out->use_wm_pack = acq->use_wm_pack;
	out->wm_mode = CAMSS_HW_WM_LINE;
	out->disable_ubwc_comp = acq->disable_ubwc_comp;
	out->num_wm = out->port->num_wm;
	if (info->res_type == CAM_ISP_IFE_OUT_RES_FD &&
	    info->format == CAM_FORMAT_Y_ONLY)
		out->num_wm = 1;

	for (i = 0; i < out->num_wm; i++) {
		struct cam_isp_camss_wm *wm = &out->wm[i];

		memset(wm, 0, sizeof(*wm));
		wm->cfg.width = info->width;
		wm->cfg.height = info->height;
		wm->cfg.packer = cam_isp_camss_packer(out->format,
			out->port->wm[i]);

		if (cam_isp_camss_is_rdi(info->res_type))
			rc = cam_isp_camss_rdi_cfg(out);
		else
			rc = cam_isp_camss_pix_cfg(out, i);
		if (rc)
			return rc;

		wm->stride = wm->cfg.stride;
	}

	out->update_format = false;
	out->limiter_enabled = false;
	out->cfg_done = false;
	out->hfr_cfg_done = false;
	out->is_dual = acq->is_dual;
	out->notify = !acq->is_dual || acq->is_master;
	out->node.cdm_ops = acq->cdm_ops;

	cam_isp_camss_vfe_cb(hw, args);
	spin_lock_irqsave(&hw->lock, flags);
	out->event_cb = args->event_cb;
	out->event_cb_priv = args->priv;
	out->node.res_state = CAM_ISP_RESOURCE_STATE_RESERVED;
	spin_unlock_irqrestore(&hw->lock, flags);

	acq->rsrc_node = &out->node;
	acq->comp_grp_id = out->port->comp;

	return 0;
}

static int cam_isp_camss_vfe_reserve(void *hw_priv, void *reserve_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_vfe_acquire_args *args = reserve_args;

	if (!hw->bound)
		return -ENODEV;

	if (arg_size != sizeof(*args))
		return -EINVAL;

	switch (args->rsrc_type) {
	case CAM_ISP_RESOURCE_VFE_IN:
		return cam_isp_camss_vfe_in_reserve(hw, args);
	case CAM_ISP_RESOURCE_VFE_OUT:
		return cam_isp_camss_vfe_out_reserve(hw, args);
	case CAM_ISP_RESOURCE_VFE_BUS_RD:
		return -ENODEV;
	default:
		CAM_ERR(CAM_ISP, "VFE[%u] rsrc_type %u unsupported",
			hw->csid_intf.hw_idx, args->rsrc_type);
		return -EINVAL;
	}
}

/*
 * cam_vfe_bus_ver3 subscribes the bus errors at the first out start and
 * drops them at the first out stop
 */
static void cam_isp_camss_bus_err(struct cam_isp_camss_hw *hw, bool enable)
{
	if (hw->bus_err_on == enable)
		return;

	WRITE_ONCE(hw->bus_err_on, enable);
	if (hw->pipe)
		camss_hw_vfe_err_enable(hw->pipe, CAMSS_HW_VFE_ERR_BUS, enable);
}

static int cam_isp_camss_vfe_release(void *hw_priv, void *release_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_isp_resource_node *node = release_args;
	struct cam_isp_camss_out *out;
	struct cam_isp_camss_in *in;
	unsigned long flags;
	bool busy = false;
	int i;

	in = cam_isp_camss_to_in(hw, node);
	out = cam_isp_camss_to_out(hw, node);
	if (!in && !out)
		return -EINVAL;

	spin_lock_irqsave(&hw->lock, flags);
	node->res_state = CAM_ISP_RESOURCE_STATE_AVAILABLE;
	if (out) {
		out->event_cb = NULL;
		out->event_cb_priv = NULL;
	}
	if (in)
		in->frame_irqs = false;

	for (i = 0; i < hw->num_in; i++)
		busy |= hw->vfe_in[i].node.res_state != CAM_ISP_RESOURCE_STATE_AVAILABLE;
	for (i = 0; i < hw->num_out; i++)
		busy |= hw->out[i].node.res_state != CAM_ISP_RESOURCE_STATE_AVAILABLE;
	if (!busy) {
		hw->vfe_event_cb = NULL;
		hw->vfe_event_cb_priv = NULL;
	}
	spin_unlock_irqrestore(&hw->lock, flags);
	node->cdm_ops = NULL;
	if (!busy) {
		cam_isp_camss_bus_err(hw, false);
		hw->vfe_ts_path = CAMSS_HW_PATH_NUM;
	}

	return 0;
}

/* Mirrors cam_vfe_top_ver4_start() and cam_vfe_top_ver4_mux_start() */
static int cam_isp_camss_vfe_in_start(struct cam_isp_camss_hw *hw,
	struct cam_isp_resource_node *node)
{
	struct cam_isp_camss_in *in = cam_isp_camss_to_in(hw, node);
	bool camif = node->res_id == CAM_ISP_HW_VFE_IN_CAMIF;
	uint32_t factor = CAM_ISP_CAMSS_EPOCH_FACTOR, epoch = 0;
	int rc;

	if (!in || !hw->pipe)
		return -EINVAL;

	if (hw->vfe_hw_info.hw_state == CAM_HW_STATE_POWER_UP) {
		rc = cam_vfe_top_apply_clock_start_stop(&hw->top_common);
		if (rc)
			return rc;

		rc = cam_vfe_top_apply_bw_start_stop(&hw->top_common);
		if (rc)
			return rc;
	}

	if (camif) {
		if (in->epoch_factor && in->epoch_factor <= 100)
			factor = in->epoch_factor;
		epoch = (in->last_line - in->first_line) * factor / 100;
		if (epoch > in->last_line)
			epoch = in->last_line;
		if (in->binned)
			epoch >>= 1;
	}

	rc = camss_hw_vfe_in_start(hw->pipe, camif, epoch);
	if (rc) {
		CAM_ERR(CAM_ISP, "VFE[%u] %s start failed rc %d",
			hw->csid_intf.hw_idx, node->res_name, rc);
		return rc;
	}

	cam_isp_camss_set_state(hw, node, CAM_ISP_RESOURCE_STATE_STREAMING);
	if (camif)
		camss_hw_vfe_err_enable(hw->pipe, CAMSS_HW_VFE_ERR_CAMIF, true);

	if (camif && in->frame_irqs) {
		hw->vfe_fsm = CAM_ISP_CAMSS_FSM_SOF;
		WRITE_ONCE(hw->vfe_overflow, false);
		rc = camss_hw_vfe_frame_enable(hw->pipe, CAMSS_HW_EV_SOF |
			CAMSS_HW_EV_EPOCH | CAMSS_HW_EV_EOF, hw->vfe_ts_path);
		if (rc) {
			CAM_ERR(CAM_ISP, "VFE[%u] frame IRQs failed rc %d",
				hw->csid_intf.hw_idx, rc);
			return rc;
		}
	}

	return 0;
}

/*
 * Mirrors cam_vfe_bus_ver3_start_comp_grp(), only the first out started in
 * a comp group subscribes to its done IRQ
 */
static bool cam_isp_camss_comp_owned(struct cam_isp_camss_hw *hw,
	uint8_t comp)
{
	int i;

	for (i = 0; i < hw->num_out; i++)
		if (hw->out[i].comp_owner && hw->out[i].port->comp == comp)
			return true;

	return false;
}

/*
 * Mirrors cam_vfe_bus_ver3_start_vfe_out(). Buffer done is reported for the
 * first plane only, the C plane completes in the same group.
 */
static int cam_isp_camss_vfe_out_start(struct cam_isp_camss_hw *hw,
	struct cam_isp_camss_out *out)
{
	struct camss_hw_reg regs[2 * CAMSS_HW_WM_MAX_REGS];
	unsigned int i;
	int n, m, rc;

	for (i = 0; i < out->num_wm; i++) {
		struct camss_hw_wm_cfg cfg = out->wm[i].cfg;

		if (cfg.ubwc && out->wm[i].ubwc_updated) {
			cfg.packer = out->wm[i].ubwc_packer;
			out->wm[i].ubwc_updated = false;
		}
		if (cfg.ubwc && out->disable_ubwc_comp)
			cfg.ubwc_cfg.mode_cfg &= ~CAM_ISP_CAMSS_UBWC_COMP_EN;

		n = camss_hw_wm_start_regs(hw->pipe, out->port->wm[i], &cfg,
			regs);
		if (n < 0)
			return n;

		if (out->hfr_cfg_done) {
			m = camss_hw_wm_hfr_regs(hw->pipe, out->port->wm[i],
				&out->hfr, &regs[n]);
			if (m < 0)
				return m;
			n += m;
		}

		rc = camss_hw_write_regs(hw->pipe, CAMSS_HW_IFE, regs, n);
		if (rc)
			return rc;
	}

	if (out->notify && !cam_isp_camss_comp_owned(hw, out->port->comp)) {
		rc = camss_hw_comp_start(hw->pipe, out->port->comp,
			out->port->wm[0]);
		if (rc)
			return rc;
		out->comp_owner = true;
	}

	cam_isp_camss_bus_err(hw, true);
	cam_isp_camss_set_state(hw, &out->node, CAM_ISP_RESOURCE_STATE_STREAMING);

	return 0;
}

static int cam_isp_camss_vfe_start(void *hw_priv, void *start_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_isp_resource_node *node = start_args;
	struct cam_isp_camss_out *out;

	if (node->res_type == CAM_ISP_RESOURCE_VFE_IN)
		return cam_isp_camss_vfe_in_start(hw, node);

	out = cam_isp_camss_to_out(hw, node);
	if (!out || !hw->pipe)
		return -EINVAL;

	return cam_isp_camss_vfe_out_start(hw, out);
}

static int cam_isp_camss_vfe_stop(void *hw_priv, void *stop_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_isp_resource_node *node = stop_args;
	struct camss_hw_reg regs[CAMSS_HW_WM_MAX_REGS];
	struct cam_isp_camss_out *out;
	bool streaming, owner;
	unsigned int idx, i;
	int n, rc;

	if (node->res_type == CAM_ISP_RESOURCE_VFE_IN) {
		struct cam_isp_camss_in *in = cam_isp_camss_to_in(hw, node);

		if (!in)
			return -EINVAL;

		idx = in - hw->vfe_in;
		if (!hw->top_common.skip_data_rst_on_stop) {
			hw->top_common.req_clk_rate[idx] = 0;
			in->epoch_factor = 0;
		}
		memset(&hw->top_common.req_axi_vote[idx], 0,
			sizeof(hw->top_common.req_axi_vote[idx]));
		hw->top_common.axi_vote_control[idx] = CAM_ISP_BW_CONTROL_EXCLUDE;
		cam_isp_camss_set_state(hw, node,
			CAM_ISP_RESOURCE_STATE_RESERVED);
		if (hw->pipe) {
			if (node->res_id == CAM_ISP_HW_VFE_IN_CAMIF) {
				camss_hw_vfe_err_enable(hw->pipe,
					CAMSS_HW_VFE_ERR_CAMIF, false);
				if (in->frame_irqs)
					camss_hw_vfe_frame_enable(hw->pipe, 0,
						CAMSS_HW_PATH_NUM);
			}
			camss_hw_vfe_in_stop(hw->pipe);
			camss_hw_vfe_sync(hw->pipe);
		}
		WRITE_ONCE(hw->vfe_overflow, false);
		return 0;
	}

	out = cam_isp_camss_to_out(hw, node);
	if (!out)
		return -EINVAL;

	streaming = out->node.res_state == CAM_ISP_RESOURCE_STATE_STREAMING;
	owner = out->comp_owner;
	out->comp_owner = false;
	cam_isp_camss_set_state(hw, node, CAM_ISP_RESOURCE_STATE_RESERVED);
	out->cfg_done = false;
	out->hfr_cfg_done = false;
	cam_isp_camss_bus_err(hw, false);
	if (hw->pipe)
		camss_hw_vfe_sync(hw->pipe);
	if (!hw->pipe || !streaming)
		return 0;

	if (owner)
		camss_hw_comp_stop(hw->pipe, out->port->comp, out->port->wm[0]);

	for (i = 0; i < out->num_wm; i++) {
		n = camss_hw_wm_stop_regs(hw->pipe, out->port->wm[i], regs);
		if (n < 0)
			return n;

		rc = camss_hw_write_regs(hw->pipe, CAMSS_HW_IFE, regs, n);
		if (rc)
			return rc;
	}

	return 0;
}

/* CAMSS has no VFE 780 core reset, its global_reset() only acknowledges */
static int cam_isp_camss_vfe_reset(void *hw_priv, void *reset_args,
	uint32_t arg_size)
{
	if (arg_size != sizeof(uint32_t))
		return -EINVAL;

	return 0;
}

static int cam_isp_camss_cdm_regs(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_get_cmd_update *args, struct camss_hw_reg *regs,
	unsigned int n)
{
	struct cam_cdm_utils_ops *cdm_util_ops = args->res->cdm_ops;
	unsigned int i;
	uint32_t size;

	if (!n) {
		args->cmd.used_bytes = 0;
		return 0;
	}

	for (i = 0; i < n; i++)
		regs[i].offset += hw->vfe_cdm_shift;

	if (!cdm_util_ops)
		return -EINVAL;

	size = cdm_util_ops->cdm_required_size_reg_random(n);
	if ((size * 4) > args->cmd.size) {
		CAM_ERR(CAM_ISP, "VFE[%u] out 0x%x cmd buf %u too small for %u",
			hw->csid_intf.hw_idx, args->res->res_id,
			args->cmd.size, size * 4);
		return -ENOMEM;
	}

	cdm_util_ops->cdm_write_regrandom(args->cmd.cmd_buf_addr, n,
		(uint32_t *)regs);
	args->cmd.used_bytes = size * 4;

	return 0;
}

#define CAM_ISP_CAMSS_BUF_REGS	(CAM_ISP_CAMSS_PLANES * 2 * CAMSS_HW_WM_MAX_REGS)

/* Mirrors cam_vfe_bus_ver3_update_wm() */
static int cam_isp_camss_buf_regs(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_get_cmd_update *args,
	struct camss_hw_reg regs[CAM_ISP_CAMSS_BUF_REGS])
{
	struct camss_hw_reg upd[CAMSS_HW_WM_MAX_REGS];
	struct cam_isp_hw_get_wm_update *wm;
	struct cam_isp_camss_out *out;
	struct camss_hw_wm_cfg cfg;
	uint32_t stride, slice_h, meta;
	unsigned int i, flags;
	int n = 0, m;

	if (!args->res || !args->wm_update)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	if (!out || !hw->pipe)
		return -EINVAL;

	wm = args->wm_update;
	if (args->use_scratch_cfg) {
		if (!out->limiter_enabled)
			CAM_WARN(CAM_ISP,
				"VFE[%u] scratch for out 0x%x with no BW limiter enabled",
				hw->csid_intf.hw_idx, out->node.res_id);
	} else if (wm->num_buf != out->num_wm || !wm->io_cfg) {
		CAM_ERR(CAM_ISP, "VFE[%u] out 0x%x num_buf %u, %u planes",
			hw->csid_intf.hw_idx, out->node.res_id, wm->num_buf,
			out->num_wm);
		return -EINVAL;
	}

	for (i = 0; i < out->num_wm; i++) {
		struct cam_isp_camss_wm *w = &out->wm[i];
		unsigned int wm_idx = out->port->wm[i];

		w->cfg.frame_header = false;
		if (!args->use_scratch_cfg && wm->frame_header &&
		    !wm->fh_enabled) {
			if (wm->frame_header & 0xff)
				CAM_ERR(CAM_ISP,
					"VFE[%u] out 0x%x frame header 0x%llx not aligned",
					hw->csid_intf.hw_idx, out->node.res_id,
					(u64)wm->frame_header);

			m = camss_hw_wm_frame_header_regs(hw->pipe, wm_idx,
				wm->frame_header & ~0xffULL, wm->local_id, &regs[n]);
			if (m > 0) {
				n += m;
				w->cfg.frame_header = true;
				wm->fh_enabled = true;
			}
		}

		if (args->use_scratch_cfg) {
			stride = wm->stride;
			slice_h = wm->slice_height;
			meta = 0;
		} else {
			stride = wm->io_cfg->planes[i].plane_stride;
			slice_h = wm->io_cfg->planes[i].slice_height;
			meta = wm->io_cfg->planes[i].meta_size;
			if (out->update_format && wm->io_cfg->format != out->format)
				CAM_WARN(CAM_ISP,
					"VFE[%u] out 0x%x format %u, io_cfg format %u",
					hw->csid_intf.hw_idx, out->node.res_id,
					out->format, wm->io_cfg->format);
		}

		flags = 0;
		if (w->stride != ALIGN(stride, 16) || !out->cfg_done) {
			flags |= CAMSS_HW_WM_UPDATE_STRIDE;
			w->stride = ALIGN(stride, 16);
		}
		if (out->update_format)
			flags |= CAMSS_HW_WM_UPDATE_PACKER;
		if (w->cfg.ubwc && w->ubwc_updated) {
			flags |= CAMSS_HW_WM_UPDATE_UBWC;
			w->ubwc_updated = false;
		}

		w->cfg.stride = stride;
		w->cfg.slice_height = slice_h;
		w->cfg.ubwc_cfg.meta_size = meta;

		cfg = w->cfg;
		if (flags & CAMSS_HW_WM_UPDATE_UBWC)
			cfg.packer = w->ubwc_packer;

		m = camss_hw_wm_update_regs(hw->pipe, wm_idx, &cfg,
			wm->image_buf[i], flags, upd);
		if (m < 0)
			return m;

		memcpy(&regs[n], upd, m * sizeof(*upd));
		n += m;

		if (w->cfg.ubwc)
			wm->image_buf_offset[i] = meta;
		else if (w->cfg.mode != CAMSS_HW_WM_LINE)
			wm->image_buf_offset[i] = w->cfg.offset;
		else
			wm->image_buf_offset[i] = 0;
	}

	out->cfg_done = true;

	return n;
}

static int cam_isp_camss_buf_update(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct camss_hw_reg regs[CAM_ISP_CAMSS_BUF_REGS];
	int n;

	if (arg_size != sizeof(struct cam_isp_hw_get_cmd_update))
		return -EINVAL;

	n = cam_isp_camss_buf_regs(hw, cmd_args, regs);
	if (n < 0)
		return n;

	return cam_isp_camss_cdm_regs(hw, cmd_args, regs, n);
}

/*
 * Mirrors cam_vfe_bus_ver3_config_wm(), which points the write masters of
 * a port at the scratch buffer by AHB outside of any request
 */
static int cam_isp_camss_buf_config(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct camss_hw_reg regs[CAM_ISP_CAMSS_BUF_REGS];
	int n;

	if (arg_size != sizeof(*args) || !args->use_scratch_cfg)
		return -EINVAL;

	n = cam_isp_camss_buf_regs(hw, args, regs);
	if (n <= 0)
		return n;

	return camss_hw_write_regs(hw->pipe, CAMSS_HW_IFE, regs, n);
}

/* Mirrors cam_vfe_bus_ver3_update_hfr() */
static int cam_isp_camss_hfr_update(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct camss_hw_reg regs[CAM_ISP_CAMSS_PLANES * CAMSS_HW_WM_MAX_REGS];
	struct cam_isp_port_hfr_config *hfr_cfg;
	struct cam_isp_camss_out *out;
	struct camss_hw_wm_hfr hfr;
	unsigned int i;
	int n = 0, m;

	if (arg_size != sizeof(*args) || !args->res || !args->data)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	if (!out || !hw->pipe)
		return -EINVAL;

	hfr_cfg = args->data;
	hfr.framedrop_pattern = hfr_cfg->framedrop_pattern;
	hfr.framedrop_period = hfr_cfg->framedrop_period;
	hfr.subsample_pattern = hfr_cfg->subsample_pattern;
	hfr.subsample_period = hfr_cfg->subsample_period;

	if (out->hfr_cfg_done && !memcmp(&hfr, &out->hfr, sizeof(hfr)))
		return cam_isp_camss_cdm_regs(hw, args, regs, 0);

	for (i = 0; i < out->num_wm; i++) {
		m = camss_hw_wm_hfr_regs(hw->pipe, out->port->wm[i], &hfr,
			&regs[n]);
		if (m < 0)
			return m;
		n += m;
	}

	out->hfr = hfr;
	out->hfr_cfg_done = true;

	return cam_isp_camss_cdm_regs(hw, args, regs, n);
}

/* Mirrors cam_vfe_bus_update_bw_limiter() */
static int cam_isp_camss_bw_limit(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct camss_hw_reg regs[CAM_ISP_CAMSS_PLANES * CAMSS_HW_WM_MAX_REGS];
	struct cam_isp_wm_bw_limiter_config *bw_cfg;
	struct cam_isp_camss_out *out;
	uint32_t counter;
	unsigned int i;
	int n = 0, m;

	if (arg_size != sizeof(*args) || !args->res || !args->data)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	if (!out || !hw->pipe)
		return -EINVAL;

	bw_cfg = args->data;
	out->limiter_enabled = false;
	for (i = 0; i < out->num_wm; i++) {
		counter = bw_cfg->counter_limit[i];
		if (counter > CAMSS_HW_WM_BW_LIMIT_MAX) {
			CAM_WARN(CAM_ISP,
				"VFE[%u] out 0x%x counter limit 0x%x capped to 0x%x",
				hw->csid_intf.hw_idx, out->node.res_id, counter,
				CAMSS_HW_WM_BW_LIMIT_MAX);
			counter = CAMSS_HW_WM_BW_LIMIT_MAX;
		}

		if (!bw_cfg->enable_limiter)
			counter = 0;

		m = camss_hw_wm_bw_limit_regs(hw->pipe, out->port->wm[i],
			counter, &regs[n]);
		if (m < 0)
			return m;
		n += m;

		out->limiter_enabled |= counter;
	}

	return cam_isp_camss_cdm_regs(hw, args, regs, n);
}

/* Mirrors cam_vfe_bus_ver3_update_wm_config() */
static int cam_isp_camss_wm_config(struct cam_isp_camss_hw *hw,
	void *cmd_args)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct cam_isp_vfe_wm_config *wm_config;
	struct cam_isp_camss_out *out;
	enum cam_isp_camss_packer packer;
	unsigned int i;

	if (!args->res)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	wm_config = args->data;
	if (!out || !wm_config || wm_config->wm_mode > CAMSS_HW_WM_INDEX)
		return -EINVAL;

	out->update_format = false;
	for (i = 0; i < out->num_wm; i++) {
		struct camss_hw_wm_cfg *cfg = &out->wm[i].cfg;

		cfg->mode = wm_config->wm_mode;
		cfg->virtual_frame = !!wm_config->virtual_frame_en;
		cfg->width = wm_config->width;
		cfg->height = i ? wm_config->height / 2 : wm_config->height;
	}

	if (wm_config->packer_format == CAM_FORMAT_BASE ||
	    wm_config->packer_format == out->format)
		return 0;

	out->update_format = true;
	out->format = wm_config->packer_format;
	for (i = 0; i < out->num_wm; i++) {
		packer = cam_isp_camss_packer(wm_config->packer_format,
			out->port->wm[i]);
		if (packer == CAM_ISP_CAMSS_PACKER_MAX) {
			CAM_ERR(CAM_ISP, "VFE[%u] out 0x%x format %u invalid",
				hw->csid_intf.hw_idx, out->node.res_id,
				wm_config->packer_format);
			return -EINVAL;
		}

		if (!i && cam_isp_camss_is_rdi(out->port->res_type) &&
		    wm_config->wm_mode != out->wm_mode) {
			out->wm_mode = wm_config->wm_mode;
			cam_isp_camss_rdi_cfg(out);
		}

		switch (wm_config->packer_format) {
		case CAM_FORMAT_PLAIN16_10:
		case CAM_FORMAT_PLAIN16_12:
		case CAM_FORMAT_PLAIN16_14:
		case CAM_FORMAT_PLAIN16_16:
			out->wm[i].cfg.packer = packer |
				BIT(CAM_ISP_CAMSS_PACK_ALIGN_SHIFT);
			break;
		default:
			break;
		}
	}

	return 0;
}

/* Mirrors cam_vfe_bus_ver3_update_ubwc_config_v2() */
static int cam_isp_camss_ubwc_v2(struct cam_isp_camss_hw *hw, void *cmd_args)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct cam_vfe_generic_ubwc_plane_config *p;
	struct cam_vfe_generic_ubwc_config *ubwc;
	struct cam_isp_camss_out *out;
	unsigned int i;

	if (!args->res || !args->data)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	if (!out)
		return -EINVAL;

	ubwc = args->data;
	for (i = 0; i < out->num_wm; i++) {
		struct cam_isp_camss_wm *w = &out->wm[i];
		struct camss_hw_wm_ubwc u;

		if (!w->cfg.ubwc) {
			CAM_ERR(CAM_ISP, "VFE[%u] out 0x%x UBWC disabled",
				hw->csid_intf.hw_idx, out->node.res_id);
			return -EINVAL;
		}

		p = &ubwc->ubwc_plane_cfg[i];
		u = w->cfg.ubwc_cfg;
		u.meta_cfg = p->meta_stride;
		u.mode_cfg = p->mode_config_0;
		if (out->disable_ubwc_comp)
			u.mode_cfg &= ~CAM_ISP_CAMSS_UBWC_COMP_EN;
		u.ctrl_2 = p->ctrl_2;
		u.lossy_thresh0 = p->lossy_threshold_0;
		u.lossy_thresh1 = p->lossy_threshold_1;
		u.off_lossy_var = p->lossy_var_offset;
		u.bw_limit = p->bandwidth_limit;

		if (memcmp(&u, &w->cfg.ubwc_cfg, sizeof(u)) ||
		    w->ubwc_packer != p->packer_config || !out->cfg_done)
			w->ubwc_updated = true;
		if (!out->is_dual && (w->cfg.h_init != p->h_init || !out->cfg_done)) {
			w->cfg.h_init = p->h_init;
			w->ubwc_updated = true;
		}

		w->cfg.ubwc_cfg = u;
		w->ubwc_packer = p->packer_config;
	}

	return 0;
}

/*
 * Mirrors cam_vfe_bus_ver3_update_stripe_cfg(). The offset is the buffer
 * offset of a frame or index mode write master and the h_init of a line
 * mode one.
 */
static int cam_isp_camss_stripe(struct cam_isp_camss_hw *hw, void *cmd_args)
{
	struct cam_isp_hw_dual_isp_update_args *args = cmd_args;
	struct cam_isp_dual_stripe_config *stripe;
	struct cam_isp_camss_out *out;
	uint32_t base;
	unsigned int i;

	if (!args->res || !args->dual_cfg)
		return -EINVAL;

	out = cam_isp_camss_to_out(hw, args->res);
	if (!out)
		return -EINVAL;

	if (args->res->res_id >= CAM_ISP_CAMSS_OUT_RES_MAX(hw))
		return 0;

	base = args->split_id * args->dual_cfg->num_ports * CAM_PACKET_MAX_PLANES +
		(args->res->res_id & 0xFF) * CAM_PACKET_MAX_PLANES;
	for (i = 0; i < out->num_wm; i++) {
		struct camss_hw_wm_cfg *cfg = &out->wm[i].cfg;

		stripe = &args->dual_cfg->stripes[base + i];
		cfg->width = stripe->width;
		if (cfg->mode == CAMSS_HW_WM_LINE)
			cfg->h_init = stripe->offset;
		else
			cfg->offset = stripe->offset;
	}

	return 0;
}

static int cam_isp_camss_last_addr(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_done_event_data *done)
{
	struct cam_isp_camss_out *out;
	unsigned long flags;

	out = cam_isp_camss_res_out(hw, done->resource_handle);
	if (!out)
		return -EINVAL;

	spin_lock_irqsave(&hw->lock, flags);
	done->last_consumed_addr = hw->pipe ?
		camss_hw_wm_last_addr(hw->pipe, out->port->wm[0]) : 0;
	spin_unlock_irqrestore(&hw->lock, flags);

	return done->last_consumed_addr ? 0 : -EINVAL;
}

/*
 * Mirrors cam_vfe_bus_get_res_for_mid(), comparing every mid of a port
 * where stock compares the first only
 */
static int cam_isp_camss_res_for_mid(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_get_cmd_update *args)
{
	struct cam_isp_hw_get_res_for_mid *get = args->data;
	bool mid_found = false;
	unsigned int i, j;

	if (!get)
		return -EINVAL;

	for (i = 0; i < hw->num_out; i++) {
		const struct cam_isp_camss_port *port = hw->out[i].port;

		for (j = 0; j < port->num_mid; j++)
			if (port->mid[j] == get->mid)
				break;
		if (j == port->num_mid)
			continue;

		mid_found = true;
		get->out_res_id = port->res_type;
		if (get->pid < 64 && (port->pid_mask & BIT_ULL(get->pid)))
			return 0;
	}

	if (!mid_found) {
		CAM_ERR(CAM_ISP, "VFE[%u] mid %u matches no out port",
			hw->csid_intf.hw_idx, get->mid);
		get->out_res_id = 0;
		return -EINVAL;
	}

	CAM_ERR(CAM_ISP, "VFE[%u] mid %u pid %u matches no out port",
		hw->csid_intf.hw_idx, get->mid, get->pid);

	return -EINVAL;
}

/* Mirrors cam_vfe_top_ver4_get_path_port_map() */
static int cam_isp_camss_path_port_map(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_path_port_map *map)
{
	unsigned int i;

	map->num_entries = 0;
	if (hw->lite)
		return 0;

	for (i = 0; i < ARRAY_SIZE(cam_isp_camss_pdlib_ports); i++) {
		map->entry[i][0] = CAM_ISP_HW_VFE_IN_PDLIB;
		map->entry[i][1] = cam_isp_camss_pdlib_ports[i];
	}
	map->num_entries = i;

	return 0;
}

/*
 * Mirrors cam_vfe_top_fcg_config() for vfe880_fcg_module_info: phase only,
 * channel 0 only, two registers per type and room for two writes
 */
static int cam_isp_camss_fcg(struct cam_isp_camss_hw *hw, void *cmd_args,
	uint32_t arg_size)
{
	struct cam_isp_hw_fcg_cmd *cmd = cmd_args;
	struct cam_isp_ch_ctx_fcg_config_internal *ch;
	struct cam_isp_predict_fcg_config_internal *pr;
	struct cam_isp_fcg_config_internal *fcg;
	struct cam_isp_hw_fcg_update *upd;
	struct cam_cdm_utils_ops *cdm;
	struct camss_hw_reg regs[CAM_ISP_CAMSS_FCG_REGS];
	unsigned int i, n = 0;
	uint32_t size;
	int m;

	if (arg_size != sizeof(*cmd) || !cmd->res || !cmd->res->cdm_ops)
		return -EINVAL;

	cdm = cmd->res->cdm_ops;
	if (cmd->get_size_flag) {
		struct cam_isp_hw_fcg_get_size *get = &cmd->u.fcg_get_size;

		get->fcg_supported = !hw->lite;
		if (hw->lite)
			return 0;

		if (!get->num_types) {
			CAM_ERR(CAM_ISP, "VFE[%u] FCG with no types",
				hw->csid_intf.hw_idx);
			return -EINVAL;
		}

		get->kmd_size = cdm->cdm_required_size_reg_random(
			get->num_types * CAM_ISP_CAMSS_FCG_TYPE_REGS);
		return 0;
	}

	upd = &cmd->u.fcg_update;
	fcg = upd->data;
	if (hw->lite || !hw->pipe || !fcg || !upd->prediction_idx ||
	    upd->prediction_idx > CAM_ISP_MAX_FCG_PREDICTIONS ||
	    fcg->num_ch_ctx > CAM_ISP_MAX_FCG_CH_CTXS) {
		CAM_ERR(CAM_ISP, "VFE[%u] FCG prediction %u invalid",
			hw->csid_intf.hw_idx, upd->prediction_idx);
		return -EINVAL;
	}

	for (i = 0; i < fcg->num_ch_ctx; i++) {
		if (n >= ARRAY_SIZE(regs)) {
			CAM_ERR(CAM_ISP, "VFE[%u] FCG channel %u exceeds %zu writes",
				hw->csid_intf.hw_idx, i, ARRAY_SIZE(regs));
			return -ENOMEM;
		}

		ch = &fcg->ch_ctx_fcg_configs[i];
		if (!(ch->fcg_enable_mask & CAM_ISP_FCG_ENABLE_PHASE))
			continue;

		if (ch->fcg_ch_ctx_id != CAM_ISP_MULTI_CTXT0_MASK) {
			CAM_ERR(CAM_ISP, "VFE[%u] FCG channel 0x%x unsupported",
				hw->csid_intf.hw_idx, ch->fcg_ch_ctx_id);
			return -EINVAL;
		}

		pr = &ch->predicted_fcg_configs[upd->prediction_idx - 1];
		m = camss_hw_vfe_fcg_phase_regs(hw->pipe, pr->phase_index_r,
			pr->phase_index_g, pr->phase_index_b, &regs[n]);
		if (m < 0)
			return m;
		n += m;
	}

	if (!n) {
		CAM_WARN(CAM_ISP, "VFE[%u] FCG config writes nothing",
			hw->csid_intf.hw_idx);
		return 0;
	}

	size = cdm->cdm_required_size_reg_random(n);
	if (size * 4 != upd->cmd_size) {
		CAM_ERR(CAM_ISP, "VFE[%u] FCG buf size %u, expected %u",
			hw->csid_intf.hw_idx, upd->cmd_size, size * 4);
		return -ENOMEM;
	}

	for (i = 0; i < n; i++)
		regs[i].offset += hw->vfe_cdm_shift;
	cdm->cdm_write_regrandom((uint32_t *)upd->cmd_buf_addr, n,
		(uint32_t *)regs);

	return 0;
}

/* Mirrors cam_vfe_top_ver4_pdaf_lcr_config(), the lite VFE has no LCR */
static int cam_isp_camss_vfe_lcr(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_get_cmd_update *args = cmd_args;
	struct cam_isp_lcr_rdi_cfg_args *cfg;
	struct camss_hw_reg regs[2];
	uint32_t rdi;
	int n;

	if (arg_size != sizeof(*args) || !args->res || !args->data)
		return -EINVAL;

	if (hw->lite) {
		args->cmd.used_bytes = 0;
		return 0;
	}

	cfg = args->data;
	rdi = cfg->ife_src_res_id - CAM_ISP_HW_VFE_IN_RDI0;
	if (cfg->ife_src_res_id < CAM_ISP_HW_VFE_IN_RDI0 || rdi > 2 || !hw->pipe) {
		CAM_ERR(CAM_ISP, "VFE[%u] LCR from in %u unsupported",
			hw->csid_intf.hw_idx, cfg->ife_src_res_id);
		return -EINVAL;
	}

	n = camss_hw_vfe_pdaf_lcr_regs(hw->pipe, rdi, cfg->is_init, regs);
	if (n < 0)
		return n;

	return cam_isp_camss_cdm_regs(hw, args, regs, n);
}

static int cam_isp_camss_vfe_init_config(struct cam_isp_camss_hw *hw,
	void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_hw_init_config_update *init_cfg = cmd_args;
	struct cam_isp_camss_in *in;

	if (arg_size != sizeof(*init_cfg))
		return -EINVAL;

	in = cam_isp_camss_to_in(hw, init_cfg->node_res);
	if (in && in->node.res_id == CAM_ISP_HW_VFE_IN_CAMIF)
		in->epoch_factor = init_cfg->init_config->epoch_cfg.epoch_factor;

	return 0;
}

/*
 * Mirrors cam_vfe_top_ver4_print_overflow_debug_info(). The hw manager
 * leaves is_bus_overflow uninitialised, so write it either way.
 */
static int cam_isp_camss_vfe_overflow(struct cam_isp_camss_hw *hw,
	struct cam_isp_hw_overflow_info *info)
{
	u32 overflow = 0, violation = 0;
	unsigned long flags;

	spin_lock_irqsave(&hw->lock, flags);
	if (hw->pipe)
		camss_hw_bus_status(hw->pipe, &overflow, &violation);
	spin_unlock_irqrestore(&hw->lock, flags);

	info->is_bus_overflow = overflow;
	CAM_ERR(CAM_ISP, "VFE[%u] overflow:%s violation:%s",
		hw->csid_intf.hw_idx, CAM_BOOL_TO_YESNO(overflow),
		CAM_BOOL_TO_YESNO(violation));
	if (overflow)
		CAM_INFO(CAM_ISP, "VFE[%u] Bus overflow status: 0x%x",
			hw->csid_intf.hw_idx, overflow);
	if (violation)
		CAM_INFO(CAM_ISP, "VFE[%u] Bus violation status: 0x%x",
			hw->csid_intf.hw_idx, violation);

	return 0;
}

/* Mirrors cam_vfe_init_hw() and cam_vfe_enable_soc_resources() */
static int cam_isp_camss_vfe_init(void *hw_priv, void *init_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);
	struct cam_ahb_vote ahb_vote;
	struct cam_axi_vote axi_vote = {0};
	int rc;

	if (hw->vfe_open_cnt++)
		return 0;

	ahb_vote.type = CAM_VOTE_ABSOLUTE;
	ahb_vote.vote.level = CAM_LOWSVS_D1_VOTE;
	axi_vote.num_paths = 1;
	if (hw->lite) {
		axi_vote.axi_path[0].path_data_type = CAM_AXI_PATH_DATA_IFE_RDI1;
	} else {
		axi_vote.axi_path[0].path_data_type = CAM_AXI_PATH_DATA_IFE_VID;
		axi_vote.axi_path[0].vote_level = CAM_CPAS_VOTE_LEVEL_LOW;
	}
	axi_vote.axi_path[0].transac_type = CAM_AXI_TRANSACTION_WRITE;
	axi_vote.axi_path[0].camnoc_bw = CAM_CPAS_DEFAULT_RT_AXI_BW;
	axi_vote.axi_path[0].mnoc_ab_bw = CAM_CPAS_DEFAULT_RT_AXI_BW;
	axi_vote.axi_path[0].mnoc_ib_bw = CAM_CPAS_DEFAULT_RT_AXI_BW;

	rc = cam_cpas_start(hw->vfe_soc_private.cpas_handle, &ahb_vote,
		&axi_vote);
	if (rc) {
		CAM_ERR(CAM_ISP, "VFE[%u] CPAS start failed rc %d",
			hw->csid_intf.hw_idx, rc);
		hw->vfe_open_cnt--;
		return rc;
	}

	hw->vfe_hw_info.hw_state = CAM_HW_STATE_POWER_UP;

	return 0;
}

static int cam_isp_camss_vfe_deinit(void *hw_priv, void *deinit_args,
	uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);

	if (!hw->vfe_open_cnt || --hw->vfe_open_cnt)
		return 0;

	hw->vfe_hw_info.hw_state = CAM_HW_STATE_POWER_DOWN;

	return cam_cpas_stop(hw->vfe_soc_private.cpas_handle);
}

/*
 * Replaces cam_soc_util_set_src_clk_rate() for the VFE top, CAMSS owns
 * the clock. The level feeds the CPAS AHB vote as on stock.
 */
static int cam_isp_camss_vfe_set_clk_rate(
	struct cam_vfe_top_priv_common *top_common, unsigned long rate,
	int32_t *clk_lvl)
{
	struct cam_isp_camss_hw *hw =
		container_of(top_common, struct cam_isp_camss_hw, top_common);
	const struct cam_isp_camss_level *levels;
	unsigned long applied;
	int i, num, rc;

	if (!hw->pipe)
		return -ENODEV;

	rc = camss_hw_set_clk_rate(hw->pipe, CAMSS_HW_IFE, rate, &applied);
	if (rc) {
		CAM_ERR(CAM_ISP, "VFE[%u] clk rate %lu failed rc %d",
			hw->csid_intf.hw_idx, rate, rc);
		return rc;
	}

	if (hw->lite) {
		levels = cam_isp_camss_vfe_lite_levels;
		num = ARRAY_SIZE(cam_isp_camss_vfe_lite_levels);
	} else {
		levels = cam_isp_camss_vfe_levels;
		num = ARRAY_SIZE(cam_isp_camss_vfe_levels);
	}

	*clk_lvl = CAM_TURBO_VOTE;
	for (i = 0; i < num; i++) {
		if (levels[i].rate >= applied) {
			*clk_lvl = levels[i].level;
			break;
		}
	}

	CAM_DBG(CAM_ISP, "VFE[%u] clk rate %lu applied %lu level %d",
		hw->csid_intf.hw_idx, rate, applied, *clk_lvl);

	return 0;
}

static int cam_isp_camss_vfe_sof_ts_addr(struct cam_isp_camss_hw *hw,
	struct cam_ife_csid_ts_reg_addr *args)
{
	enum camss_hw_path p = cam_isp_camss_res_path(hw, args->res_id);

	if (args->get_addr || p == CAMSS_HW_PATH_NUM)
		return -EINVAL;

	hw->vfe_ts_path = p;

	return 0;
}

static int cam_isp_camss_vfe_process_cmd(void *hw_priv,
	uint32_t cmd_type, void *cmd_args, uint32_t arg_size)
{
	struct cam_isp_camss_hw *hw = cam_isp_camss_vfe_hw(hw_priv);

	switch (cmd_type) {
	case CAM_ISP_HW_CMD_GET_WM_SECURE_MODE: {
		struct cam_isp_hw_get_cmd_update *args = cmd_args;

		*((uint32_t *)args->data) = CAM_SECURE_MODE_NON_SECURE;
		return 0;
	}
	case CAM_ISP_HW_CMD_GET_BUF_UPDATE:
		return cam_isp_camss_buf_update(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_BUF_UPDATE:
		return cam_isp_camss_buf_config(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_GET_HFR_UPDATE:
		return cam_isp_camss_hfr_update(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_WM_BW_LIMIT_CONFIG:
		return cam_isp_camss_bw_limit(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_WM_CONFIG_UPDATE:
		return cam_isp_camss_wm_config(hw, cmd_args);
	case CAM_ISP_HW_CMD_GET_LAST_CONSUMED_ADDR:
		return cam_isp_camss_last_addr(hw, cmd_args);
	case CAM_ISP_HW_CMD_QUERY_CAP:
		return cam_isp_camss_vfe_query_cap(hw, cmd_args);
	case CAM_ISP_HW_CMD_GET_PATH_PORT_MAP:
		return cam_isp_camss_path_port_map(hw, cmd_args);
	case CAM_ISP_HW_CMD_UBWC_UPDATE:
		CAM_ERR(CAM_ISP, "VFE[%u] UBWC config v1 unsupported",
			hw->csid_intf.hw_idx);
		return -EINVAL;
	case CAM_ISP_HW_CMD_UBWC_UPDATE_V2:
		return cam_isp_camss_ubwc_v2(hw, cmd_args);
	case CAM_ISP_HW_CMD_STRIPE_UPDATE:
		return cam_isp_camss_stripe(hw, cmd_args);
	case CAM_ISP_HW_CMD_STOP_BUS_ERR_IRQ:
		if (hw->pipe)
			camss_hw_vfe_err_enable(hw->pipe, CAMSS_HW_VFE_ERR_BUS,
				false);
		return 0;
	case CAM_ISP_HW_CMD_CLOCK_UPDATE:
		return cam_vfe_top_clock_update(&hw->top_common, cmd_args,
			arg_size);
	case CAM_ISP_HW_CMD_BW_UPDATE:
		return cam_vfe_top_bw_update(&hw->vfe_soc_private,
			&hw->top_common, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_BW_UPDATE_V2:
		return cam_vfe_top_bw_update_v2(&hw->vfe_soc_private,
			&hw->top_common, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_BW_CONTROL:
		return cam_vfe_top_bw_control(&hw->vfe_soc_private,
			&hw->top_common, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_APPLY_CLK_BW_UPDATE:
		return cam_vfe_top_apply_clk_bw_update(&hw->top_common,
			cmd_args, arg_size);
	case CAM_ISP_HW_CMD_GET_CHANGE_BASE:
		return cam_isp_camss_get_base(hw, &hw->vfe_hw_info.soc_info,
			cmd_args, arg_size);
	case CAM_ISP_HW_CMD_QUERY_REGSPACE_DATA:
		*((struct cam_hw_soc_info **)cmd_args) = &hw->vfe_hw_info.soc_info;
		return 0;
	case CAM_ISP_HW_CMD_INIT_CONFIG_UPDATE:
		return cam_isp_camss_vfe_init_config(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_RDI_LCR_CFG:
		return cam_isp_camss_vfe_lcr(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_FCG_CONFIG:
		return cam_isp_camss_fcg(hw, cmd_args, arg_size);
	case CAM_ISP_HW_CMD_GET_RES_FOR_MID:
		return cam_isp_camss_res_for_mid(hw, cmd_args);
	case CAM_ISP_HW_CMD_BLANKING_UPDATE:
		CAM_ERR(CAM_ISP, "VFE[%u] blanking update unsupported",
			hw->csid_intf.hw_idx);
		return -EINVAL;
	case CAM_ISP_HW_NOTIFY_OVERFLOW:
		WRITE_ONCE(hw->vfe_overflow, true);
		return cam_isp_camss_vfe_overflow(hw, cmd_args);
	case CAM_ISP_HW_CMD_GET_SET_PRIM_SOF_TS_ADDR:
		return cam_isp_camss_vfe_sof_ts_addr(hw, cmd_args);
	default:
		CAM_DBG(CAM_ISP, "VFE[%u] unhandled cmd %u",
			hw->csid_intf.hw_idx, cmd_type);
		return 0;
	}
}

static struct cam_hw_ops cam_isp_camss_vfe_ops = {
	.get_hw_caps = cam_isp_camss_vfe_get_caps,
	.init = cam_isp_camss_vfe_init,
	.deinit = cam_isp_camss_vfe_deinit,
	.reserve = cam_isp_camss_vfe_reserve,
	.release = cam_isp_camss_vfe_release,
	.start = cam_isp_camss_vfe_start,
	.stop = cam_isp_camss_vfe_stop,
	.reset = cam_isp_camss_vfe_reset,
	.process_cmd = cam_isp_camss_vfe_process_cmd,
};

static struct cam_isp_camss_hw *cam_isp_camss_soc_hw(
	struct cam_hw_soc_info *soc_info, bool *vfe)
{
	struct cam_isp_camss_hw *hw;
	int i;

	for (i = 0; i < CAM_ISP_CAMSS_NUM_HW; i++) {
		hw = &cam_isp_camss_hw[i];
		if (soc_info == &hw->csid_soc_info ||
		    soc_info == &hw->vfe_hw_info.soc_info) {
			*vfe = soc_info == &hw->vfe_hw_info.soc_info;
			return hw;
		}
	}

	return NULL;
}

/* Offsets follow the stock register map, where a lite VFE starts at its CSID */
static void cam_isp_camss_soc_block(struct cam_isp_camss_hw *hw, bool vfe,
	uint32_t base_index, uint32_t offset, enum camss_hw_block *block,
	uint32_t *reg)
{
	*reg = offset;

	if (!vfe)
		*block = base_index == CAM_ISP_CAMSS_CSID_TOP_BASE ?
			CAMSS_HW_CSID_WRAPPER : CAMSS_HW_CSID;
	else if (offset < hw->vfe_cdm_shift)
		*block = CAMSS_HW_CSID;
	else {
		*block = CAMSS_HW_IFE;
		*reg = offset - hw->vfe_cdm_shift;
	}
}

static uint32_t cam_isp_camss_soc_read(struct cam_hw_soc_info *soc_info,
	uint32_t base_index, uint32_t offset)
{
	struct cam_isp_camss_hw *hw;
	enum camss_hw_block block;
	unsigned long flags;
	uint32_t reg, val = 0;
	int rc = -ENODEV;
	bool vfe;

	hw = cam_isp_camss_soc_hw(soc_info, &vfe);
	if (!hw || base_index >= soc_info->num_reg_map)
		return 0;

	if (vfe && base_index == CAM_ISP_CAMSS_VFE_CAMNOC_BASE) {
		if (offset & 3 || offset >= soc_info->reg_map[base_index].size)
			rc = -EINVAL;
		else
			rc = cam_cpas_reg_read(hw->vfe_soc_private.cpas_handle,
				CAM_CPAS_REGBASE_CAMNOC, offset, true, &val);
	} else {
		cam_isp_camss_soc_block(hw, vfe, base_index, offset, &block,
			&reg);
		spin_lock_irqsave(&hw->lock, flags);
		if (hw->pipe)
			rc = camss_hw_read_reg(hw->pipe, block, reg, &val);
		spin_unlock_irqrestore(&hw->lock, flags);
	}

	if (rc)
		CAM_ERR_RATE_LIMIT(CAM_ISP, "CAMSS[%u] read of 0x%x base %u failed rc %d",
			hw->csid_intf.hw_idx, offset, base_index, rc);

	return rc ? 0 : val;
}

static int cam_isp_camss_soc_write(struct cam_hw_soc_info *soc_info,
	uint32_t base_index, uint32_t offset, uint32_t data)
{
	struct cam_isp_camss_hw *hw;
	enum camss_hw_block block;
	struct camss_hw_reg reg;
	unsigned long flags;
	int rc = -ENODEV;
	bool vfe;

	hw = cam_isp_camss_soc_hw(soc_info, &vfe);
	if (!hw || base_index)
		return -EINVAL;

	cam_isp_camss_soc_block(hw, vfe, base_index, offset, &block,
		&reg.offset);
	reg.value = data;
	spin_lock_irqsave(&hw->lock, flags);
	if (hw->pipe)
		rc = camss_hw_write_regs(hw->pipe, block, &reg, 1);
	spin_unlock_irqrestore(&hw->lock, flags);

	if (rc)
		CAM_ERR_RATE_LIMIT(CAM_ISP, "CAMSS[%u] write of 0x%x failed rc %d",
			hw->csid_intf.hw_idx, offset, rc);

	return rc;
}

static const struct cam_soc_reg_ops cam_isp_camss_soc_reg_ops = {
	.read = cam_isp_camss_soc_read,
	.write = cam_isp_camss_soc_write,
};

static int cam_isp_camss_reg(struct device_node *np, const char *name,
	struct resource *res)
{
	int i;

	i = of_property_match_string(np, "reg-names", name);
	if (i < 0 || of_address_to_resource(np, i, res))
		return -ENODEV;

	return 0;
}

static int cam_isp_camss_block_reg(struct device_node *np, const char *fmt,
	uint32_t idx, struct resource *res)
{
	char name[16];

	snprintf(name, sizeof(name), fmt, idx);
	if (cam_isp_camss_reg(np, name, res)) {
		CAM_ERR(CAM_ISP, "no %s range in the camss node", name);
		return -ENODEV;
	}

	return 0;
}

/*
 * The RT-CDM writes these blocks by DMA at their offset from the RT
 * wrapper origin. CAMSS keeps the only CPU mapping, mem_base stays NULL
 * and CPU register access goes through the claimed pipe.
 */
static int cam_isp_camss_fill_soc(resource_size_t start, resource_size_t end,
	u64 rt_base, struct cam_hw_soc_info *soc_info)
{
	if (start < rt_base || end < start)
		return -EINVAL;

	memset(soc_info, 0, sizeof(*soc_info));
	soc_info->num_mem_block = 1;
	soc_info->num_reg_map = 1;
	soc_info->mem_block_cam_base[0] = start - rt_base;
	soc_info->reg_map[0].mem_cam_base = start - rt_base;
	soc_info->reg_map[0].size = end - start + 1;
	soc_info->reg_ops = &cam_isp_camss_soc_reg_ops;

	return 0;
}

/* Dump-only register space, read through reg_ops at its own offsets */
static void cam_isp_camss_add_map(struct cam_hw_soc_info *soc_info,
	const struct resource *res)
{
	soc_info->reg_map[soc_info->num_reg_map++].size = resource_size(res);
}

/*
 * A lite VFE is addressed from the base of its CSID, as stock maps the
 * pair as one range, so that CamX offsets reach the same registers.
 */
static int cam_isp_camss_hw_regs(struct cam_isp_camss_hw *hw,
	struct device_node *np, const u64 *rt_base,
	const struct resource *camnoc, uint32_t idx)
{
	struct resource csid, vfe, wrapper;
	resource_size_t vfe_start;
	uint32_t i = hw->lite ? idx - CAM_ISP_CAMSS_NUM_FULL : idx;
	int rc;

	rc = cam_isp_camss_block_reg(np, hw->lite ? "csid_lite%u" : "csid%u",
		i, &csid);
	if (rc)
		return rc;

	rc = cam_isp_camss_block_reg(np, hw->lite ? "vfe_lite%u" : "vfe%u",
		i, &vfe);
	if (rc)
		return rc;

	vfe_start = hw->lite ? csid.start : vfe.start;
	if (vfe.start < vfe_start)
		return -EINVAL;
	hw->vfe_cdm_shift = vfe.start - vfe_start;

	rc = cam_isp_camss_fill_soc(csid.start, csid.end, rt_base[hw->lite],
		&hw->csid_soc_info);
	if (rc)
		return rc;

	rc = cam_isp_camss_fill_soc(vfe_start, vfe.end, rt_base[hw->lite],
		&hw->vfe_hw_info.soc_info);
	if (rc || hw->lite)
		return rc;

	/* The stock full CSID and VFE carry csid_top and cam_camnoc as base 1 */
	if (!cam_isp_camss_reg(np, "csid_wrapper", &wrapper))
		cam_isp_camss_add_map(&hw->csid_soc_info, &wrapper);
	if (camnoc)
		cam_isp_camss_add_map(&hw->vfe_hw_info.soc_info, camnoc);

	return 0;
}

static int cam_isp_camss_hw_fill(struct cam_isp_camss_hw *hw, uint32_t idx)
{
	uint32_t i;

	hw->vfe_intf.hw_intf = kzalloc(sizeof(*hw->vfe_intf.hw_intf),
		GFP_KERNEL);
	if (!hw->vfe_intf.hw_intf)
		return -ENOMEM;

	spin_lock_init(&hw->lock);
	INIT_LIST_HEAD(&hw->evt_free);

	hw->vfe_ts_path = CAMSS_HW_PATH_NUM;
	hw->sfe = -1;
	hw->lite = idx >= CAM_ISP_CAMSS_NUM_FULL;
	hw->num_rdi = hw->lite ? CAM_ISP_CAMSS_LITE_RDI_MAX : CAM_ISP_CAMSS_RDI_MAX;
	hw->num_in = hw->lite ? CAM_ISP_CAMSS_LITE_RDI_MAX : CAM_ISP_CAMSS_IN_MAX;
	hw->num_out = hw->lite ? ARRAY_SIZE(cam_isp_camss_lite_ports) :
		ARRAY_SIZE(cam_isp_camss_full_ports);

	hw->csid_intf.hw_idx = idx;
	hw->csid_intf.hw_ops = cam_isp_camss_csid_ops;
	hw->csid_intf.hw_priv = hw;

	hw->vfe_intf.hw_intf->hw_idx = idx;
	hw->vfe_intf.hw_intf->hw_ops = cam_isp_camss_vfe_ops;
	hw->vfe_intf.hw_intf->hw_priv = &hw->vfe_hw_info;
	hw->vfe_hw_info.core_info = hw;
	hw->vfe_hw_info.hw_state = CAM_HW_STATE_POWER_DOWN;

	if (!hw->lite) {
		set_bit(CAMSS_HW_PATH_IPP, &hw->path_avail);
		set_bit(CAMSS_HW_PATH_PPP, &hw->path_avail);
	}
	for (i = 0; i < hw->num_rdi; i++)
		set_bit(CAMSS_HW_PATH_RDI0 + i, &hw->path_avail);

	for_each_set_bit(i, &hw->path_avail, CAMSS_HW_PATH_NUM) {
		struct cam_isp_resource_node *node = &hw->paths[i].node;

		node->res_type = CAM_ISP_RESOURCE_PIX_PATH;
		node->res_state = CAM_ISP_RESOURCE_STATE_AVAILABLE;
		node->hw_intf = &hw->csid_intf;
		if (i == CAMSS_HW_PATH_IPP) {
			node->res_id = CAM_IFE_PIX_PATH_RES_IPP;
			snprintf(node->res_name, sizeof(node->res_name),
				"csid_%u_ipp", idx);
		} else if (i == CAMSS_HW_PATH_PPP) {
			node->res_id = CAM_IFE_PIX_PATH_RES_PPP;
			snprintf(node->res_name, sizeof(node->res_name),
				"csid_%u_ppp", idx);
		} else {
			node->res_id = CAM_IFE_PIX_PATH_RES_RDI_0 +
				i - CAMSS_HW_PATH_RDI0;
			snprintf(node->res_name, sizeof(node->res_name),
				"csid_%u_rdi_%u", idx, i - CAMSS_HW_PATH_RDI0);
		}
	}

	/* The stock VFE 880 top lists CAMIF and PDLIB first, then the RDIs */
	for (i = 0; i < hw->num_in; i++) {
		struct cam_isp_resource_node *in = &hw->vfe_in[i].node;
		uint32_t rdi = hw->lite ? i : i - 2;

		in->res_type = CAM_ISP_RESOURCE_VFE_IN;
		in->res_state = CAM_ISP_RESOURCE_STATE_AVAILABLE;
		in->hw_intf = hw->vfe_intf.hw_intf;
		if (!hw->lite && i == 0) {
			in->res_id = CAM_ISP_HW_VFE_IN_CAMIF;
			snprintf(in->res_name, sizeof(in->res_name),
				"vfe_%u_in_camif", idx);
		} else if (!hw->lite && i == 1) {
			in->res_id = CAM_ISP_HW_VFE_IN_PDLIB;
			snprintf(in->res_name, sizeof(in->res_name),
				"vfe_%u_in_pdlib", idx);
		} else {
			in->res_id = CAM_ISP_HW_VFE_IN_RDI0 + rdi;
			snprintf(in->res_name, sizeof(in->res_name),
				"vfe_%u_in_rdi_%u", idx, rdi);
		}
	}

	memset(hw->wm_out, -1, sizeof(hw->wm_out));
	for (i = 0; i < hw->num_out; i++) {
		struct cam_isp_resource_node *out = &hw->out[i].node;

		hw->out[i].port = hw->lite ? &cam_isp_camss_lite_ports[i] :
			&cam_isp_camss_full_ports[i];
		hw->wm_out[hw->out[i].port->wm[0]] = i;

		out->res_type = CAM_ISP_RESOURCE_VFE_OUT;
		out->res_id = hw->out[i].port->res_type;
		out->res_state = CAM_ISP_RESOURCE_STATE_AVAILABLE;
		out->hw_intf = hw->vfe_intf.hw_intf;
		snprintf(out->res_name, sizeof(out->res_name),
			"vfe_%u_out_0x%x", idx, out->res_id);
	}

	return 0;
}

int cam_ife_csid_hw_init(struct cam_hw_intf **ife_csid_hw,
	uint32_t hw_idx)
{
	if (hw_idx >= CAM_ISP_CAMSS_NUM_HW || !cam_isp_camss_hw[hw_idx].bound)
		return -1;

	*ife_csid_hw = &cam_isp_camss_hw[hw_idx].csid_intf;

	return 0;
}

int cam_vfe_hw_init(struct cam_isp_hw_intf_data **vfe_hw_intf,
	uint32_t hw_idx)
{
	if (hw_idx >= CAM_ISP_CAMSS_NUM_HW || !cam_isp_camss_hw[hw_idx].bound)
		return -ENODEV;

	*vfe_hw_intf = &cam_isp_camss_hw[hw_idx].vfe_intf;

	return 0;
}

void cam_vfe_get_num_ifes(uint32_t *num_ifes)
{
	uint32_t i;

	*num_ifes = 0;
	for (i = 0; i < CAM_ISP_CAMSS_NUM_HW; i++)
		if (cam_isp_camss_hw[i].bound && !cam_isp_camss_hw[i].lite)
			(*num_ifes)++;
}

void cam_vfe_get_num_ife_lites(uint32_t *num_ife_lites)
{
	uint32_t i;

	*num_ife_lites = 0;
	for (i = 0; i < CAM_ISP_CAMSS_NUM_HW; i++)
		if (cam_isp_camss_hw[i].bound && cam_isp_camss_hw[i].lite)
			(*num_ife_lites)++;
}

static int cam_isp_camss_hw_setup(struct cam_isp_camss_hw *hw,
	struct device *dev, uint32_t idx)
{
	struct cam_hw_soc_info *soc_info = &hw->vfe_hw_info.soc_info;
	struct cam_cpas_register_params cpas = {0};
	uint32_t i;
	int rc;

	soc_info->index = idx;
	soc_info->dev = dev;
	soc_info->soc_private = &hw->vfe_soc_private;
	hw->csid_soc_info.index = idx;
	hw->csid_soc_info.dev = dev;

	hw->binning = cam_cpas_is_feature_supported(
		CAM_CPAS_QCFA_BINNING_ENABLE, CAM_CPAS_HW_IDX_ANY, NULL);

	hw->top_common.num_mux = hw->num_in;
	hw->top_common.hw_idx = idx;
	hw->top_common.soc_info = soc_info;
	hw->top_common.set_clk_rate = cam_isp_camss_vfe_set_clk_rate;
	for (i = 0; i < hw->num_in; i++) {
		hw->top_common.mux_rsrc[i].res_type = CAM_ISP_RESOURCE_VFE_IN;
		hw->top_common.mux_rsrc[i].res_id = hw->vfe_in[i].node.res_id;
		hw->top_common.axi_vote_control[i] = CAM_ISP_BW_CONTROL_EXCLUDE;
	}

	strscpy(cpas.identifier, "ife", sizeof(cpas.identifier));
	cpas.cell_index = idx;
	cpas.dev = dev;
	rc = cam_cpas_register_client(&cpas);
	if (rc) {
		CAM_ERR(CAM_ISP, "VFE[%u] CPAS register failed rc %d", idx, rc);
		return rc;
	}
	hw->vfe_soc_private.cpas_handle = cpas.client_handle;
	hw->vfe_cpas_registered = true;

	memset(&cpas, 0, sizeof(cpas));
	strscpy(cpas.identifier, "csid", sizeof(cpas.identifier));
	cpas.cell_index = idx;
	cpas.dev = dev;
	rc = cam_cpas_register_client(&cpas);
	if (rc) {
		CAM_ERR(CAM_ISP, "CSID[%u] CPAS register failed rc %d", idx, rc);
		return rc;
	}
	hw->csid_cpas_handle = cpas.client_handle;
	hw->csid_cpas_registered = true;

	if (hw->lite)
		return 0;

	rc = cam_irq_controller_init("csid_sfe_done",
		(void __iomem __force *)hw->sfe_done_regs,
		&cam_isp_camss_sfe_done_info, &hw->sfe_done_ctrl);
	if (rc)
		CAM_ERR(CAM_ISP, "CSID[%u] SFE done controller failed rc %d",
			idx, rc);

	return rc;
}

static void cam_isp_camss_hw_free(struct cam_isp_camss_hw *hw)
{
	if (hw->sfe_done_ctrl)
		cam_irq_controller_deinit(&hw->sfe_done_ctrl);
	if (hw->csid_cpas_registered)
		cam_cpas_unregister_client(hw->csid_cpas_handle);
	if (hw->vfe_cpas_registered)
		cam_cpas_unregister_client(hw->vfe_soc_private.cpas_handle);
	hw->csid_cpas_registered = false;
	hw->vfe_cpas_registered = false;
	hw->bound = false;
	kfree(hw->vfe_intf.hw_intf);
	hw->vfe_intf.hw_intf = NULL;
}

static int cam_isp_camss_component_bind(struct device *dev,
	struct device *master_dev, void *data)
{
	struct device_node *camss_np, *cpas_np;
	struct resource camnoc;
	bool has_camnoc = false;
	struct camss *camss;
	u64 rt_base[2];
	uint32_t i;
	int rc;

	camss_np = of_parse_phandle(dev->of_node, "qcom,camss", 0);
	if (!camss_np) {
		CAM_ERR(CAM_ISP, "no qcom,camss phandle");
		return -ENODEV;
	}

	if (of_property_read_u64_array(camss_np, "qcom,rt-wrapper-base",
			rt_base, ARRAY_SIZE(rt_base))) {
		CAM_ERR(CAM_ISP, "no full and lite qcom,rt-wrapper-base on the camss node");
		rc = -ENODEV;
		goto err_node;
	}

	cpas_np = of_find_compatible_node(NULL, NULL, "qcom,cam-cpas");
	if (cpas_np) {
		has_camnoc = !cam_isp_camss_reg(cpas_np, "cam_camnoc", &camnoc);
		of_node_put(cpas_np);
	}

	camss = camss_hw_get(dev, camss_np);
	if (IS_ERR(camss)) {
		rc = PTR_ERR(camss);
		goto err_node;
	}

	for (i = 0; i < CAM_ISP_CAMSS_NUM_HW; i++) {
		struct cam_isp_camss_hw *hw = &cam_isp_camss_hw[i];

		memset(hw, 0, sizeof(*hw));
		hw->camss = camss;
		rc = cam_isp_camss_hw_fill(hw, i);
		if (rc)
			goto err_release;

		rc = cam_isp_camss_hw_regs(hw, camss_np, rt_base,
			has_camnoc ? &camnoc : NULL, i);
		if (rc) {
			CAM_ERR(CAM_ISP, "CAMSS[%u] register ranges invalid rc %d",
				i, rc);
			cam_isp_camss_hw_free(hw);
			goto err_release;
		}

		rc = cam_isp_camss_hw_setup(hw, dev, i);
		if (rc) {
			cam_isp_camss_hw_free(hw);
			goto err_release;
		}

		hw->bound = true;
	}

	of_node_put(camss_np);
	CAM_INFO(CAM_ISP, "CAMSS ISP bound, %u pipes", CAM_ISP_CAMSS_NUM_HW);

	return 0;

err_release:
	while (i--)
		cam_isp_camss_hw_free(&cam_isp_camss_hw[i]);
err_node:
	of_node_put(camss_np);

	return rc;
}

static void cam_isp_camss_component_unbind(struct device *dev,
	struct device *master_dev, void *data)
{
	uint32_t i;

	for (i = 0; i < CAM_ISP_CAMSS_NUM_HW; i++)
		cam_isp_camss_hw_free(&cam_isp_camss_hw[i]);
}

static const struct component_ops cam_isp_camss_component_ops = {
	.bind = cam_isp_camss_component_bind,
	.unbind = cam_isp_camss_component_unbind,
};

static int cam_isp_camss_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &cam_isp_camss_component_ops);
}

static void cam_isp_camss_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &cam_isp_camss_component_ops);
}

static const struct of_device_id cam_isp_camss_dt_match[] = {
	{ .compatible = "qcom,cam-isp-camss" },
	{}
};

struct platform_driver cam_isp_camss_driver = {
	.probe = cam_isp_camss_probe,
	CAM_PLATFORM_REMOVE(cam_isp_camss_remove),
	.driver = {
		.name = "cam_isp_camss",
		.of_match_table = cam_isp_camss_dt_match,
		.suppress_bind_attrs = true,
	},
};

int cam_isp_camss_init_module(void)
{
	return platform_driver_register(&cam_isp_camss_driver);
}

void cam_isp_camss_exit_module(void)
{
	platform_driver_unregister(&cam_isp_camss_driver);
}
