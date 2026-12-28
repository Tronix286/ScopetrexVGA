#include "../include.h"
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/timer.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include <math.h>
#include <string.h>

#define DBG_INFO
#define LED_PIN 25
#define CHECK_ERR() while (res != DISPHSTX_ERR_OK) { GPIO_Flip(LED_PIN); WaitMs(100); }

ALIGNED u8 Box[WWIDTH*HHEIGHT];
ALIGNED u8 FBuf[WWIDTH*HHEIGHT];
ALIGNED u16 MyPal[256];

// Runtime values of the tunable parameters (edited with the encoder menu). Defaults: see params[] table below.
static int p_xmul, p_ymul, p_xoff, p_yoff, p_filt, p_medx, p_medy, p_xhyst, p_yhyst, p_wxb, p_wyb, p_zblack, p_zshift, p_zmin, p_lines, p_jump, p_persist, p_bloom, p_scomp, p_sref, p_snap, p_debug, p_pal;

// ======================= tunable parameters =======================
// Legend: [range] = sensible limits, (default) = value the code was tuned with.
// NOTE: the names below are aliases of runtime variables p_*; the real defaults/limits are in params[].
//
// ---- 1. Screen mapping --------------------------------------------------------
// raw = 12-bit ADC code 0..4095.   pixel = raw * MUL / 256 - OFF.
// The visible screen is 640 x 350 px, so the raw span shown on screen is
// 640*256/X_MUL (X) and 350*256/Y_MUL (Y) counts. With 85/51: ~1928 / ~1757 counts.
// MUL = picture size (bigger = bigger picture, picture grows around the raw=0 point).
// OFF = shift in pixels (bigger = picture moves left/up). 1 step = 1 pixel.
#define X_MUL      p_xmul        // [40..200]  (85)  horizontal scale. +1 makes the picture ~1.2% wider
#define Y_MUL      p_ymul        // [25..120]  (51)  vertical scale.   +1 makes the picture ~2% taller
#define X_OFF      p_xoff       // [0..1000]  (320) horizontal position; larger = picture goes left
#define Y_OFF      p_yoff       // [0..1000]  (265) vertical position;   larger = picture goes up

// ---- 2. XY noise filtering ------------------------------------------------------
// Order of processing for every sample: median (MED_*) -> hysteresis (*_HYST)
// -> low-pass filter (FILT_SHIFT) -> time alignment with Z (WX/WY).
//
// FILT_SHIFT: one-pole low-pass, k = 1/2^FILT_SHIFT.
//   0 = off (sharp, noisy), 1 = k 1/2 (default), 2 = k 1/4, 3 = k 1/8 (smooth, blurry corners).
//   Each +1 adds ~1 ADC cycle of lag: raise WX_BASE and WY_BASE by about 8..12.
#define FILT_SHIFT p_filt         // [0..3] (1)
// MED_X / MED_Y: median-of-3 on raw values, removes single-sample spikes. Adds 1 ADC cycle delay
// (compensated automatically in WX/WY below). 0 = off, 1 = on.
#define MED_X      p_medx         // [0,1] (0)
#define MED_Y      p_medy         // [0,1] (1)  helps with spikes on horizontal lines
// X_HYST / Y_HYST: deadband in ADC counts. A new value is accepted only if it differs from the
// previous accepted one by more than this. Removes +-1..2 count jitter on static lines.
// 1 count = 0.33 px in X (X_MUL 85) and 0.2 px in Y (Y_MUL 51). Values > 4 make slow slanted
// lines look stepped.
#define X_HYST     p_xhyst         // [0..4] (0 = off)
#define Y_HYST     p_yhyst         // [0..4] (2)

// WX_BASE / WY_BASE: the position of the beam is interpolated to the moment Z was sampled,
// in 1/16 of an ADC cycle (one cycle = 4 channel slots, ~3 us at 125 MHz ADC clock).
//   0  = position at the previous X/Y sample,  16 = position at the current X/Y sample,
//   >16 = extrapolation (compensates filter lag; also amplifies noise).
// Ideal without filtering: WX 8, WY 4. Add ~16 for FILT_SHIFT 1.
// Symptom of wrong value: text or lines drawn forward/backward are shifted against each other
// ("comb" or double lines). Tune WX for horizontal shift, WY for vertical shift, steps of 2..4.
#define WX_BASE    p_wxb        // [0..48] (24)
#define WY_BASE    p_wyb        // [0..48] (20)
#define WX         (WX_BASE - 16*MED_X)   // median delay compensation: do not edit
#define WY         (WY_BASE - 16*MED_Y)   // do not edit

// ---- 3. Brightness (Z channel) ---------------------------------------------------
// brightness a = (z - Z_BLACK) >> Z_SHIFT, limited to 0..63 (63 = full white).
// Full brightness is reached at z = Z_BLACK + (63 << Z_SHIFT).
#define Z_BLACK    p_zblack       // [0..3000] (512) Z code at which the beam is off. Raise it to hide dim lines
                          //           (e.g. the 5 weakest lines of the intensity test), lower it to show them.
#define Z_SHIFT    p_zshift         // [2..7] (4) contrast: each +1 halves the brightness change per Z step.
                          //           Raise it when bright lines saturate (clip at 63), lower when everything is dim.
#define Z_MIN_ON   p_zmin         // [0..20] (3) points dimmer than this are not drawn at all (kills faint
                          //           noise glow); raise to ~6..10 if blanked parts still glimmer.

// ---- 4. Drawing ------------------------------------------------------------------
#define DRAW_LINES p_lines         // [0,1] (1) 1 = draw lines between consecutive samples, 0 = dots only (faster, looks sparse)
#define MAX_JUMP   p_jump         // [2..16] (6) pixels. Longer steps between two samples are treated as a beam
                          //           jump (new dot) and not connected. Raise if long fast lines look dotted,
                          //           lower if unwanted lines appear between separate objects.
#define PERSIST_K  p_persist         // [0..15] (8) phosphor afterglow. Each display frame (~14 ms) the previous image is
                          //           multiplied by K/16. 0 = none, 8 = 0.5 (~20 ms), 12 = 0.75 (~50 ms),
                          //           14 = 0.875 (~100 ms). Larger = less flicker but trails behind moving objects.
#define SNAP       p_snap          // [0..1] (0) 1 = every point lights exactly one pixel (no sub-pixel weights): sharper, steadier text
#define BLOOM_W    p_bloom         // [0..8] (4) CRT glow: each point also lights its 4 neighbours with brightness
                          //           = a * PGAIN * BLOOM_W / 256. 0 = off, 2..3 subtle, 6..8 strong.
                          //           Costs render time (watch rt on screen).
#define SPEED_COMP p_scomp         // [0..16] (8) beam speed compensation: fast lines are dimmer, as on a real CRT
                          //           (same energy spread over a longer path). 0 = off (every pixel of a line gets
                          //           full brightness), 16 = full physics (brightness per pixel ~ 1/speed).
                          //           Dims lines that move more than SPEED_REF pixels per ADC sample.
#define SPEED_REF  p_sref         // [1..6] (2) pixels per ADC sample up to which brightness is not reduced.
                          //           Raise it if ordinary lines became too dim; lower for stronger effect.
                          //           For a visible effect raise MAX_JUMP to 10..14 so fast lines stay connected.
#define PGAIN      (16 - PERSIST_K)   // keeps steady-state brightness constant: do not edit
#define SPLAT_SH   11
#define SPLAT_RND  (1 << (SPLAT_SH - 1))   // always round to nearest: floor lost up to ~0.5 LSB per weight, dim lines flickered

// ---- 5. Timing ---------------------------------------------------------------------
// Length of one Vectrex frame. The window (number of samples drawn per display frame) is
// calibrated automatically as: window = measured sample rate * VECTREX_FRAME_US.
#define VECTREX_FRAME_US 20000   // [19000..21000] (20000 = 50 Hz). Change only if the game runs at another frame rate;
                                 // too short = part of the picture missing, too long = picture doubled/brighter.
// Display frame period of the video mode (640x350 @ ~70 Hz). Used only to time the start of rendering.
#define VSYNC_US    14270        // [do not edit] must match the video mode; shown on screen as dt
// Rendering starts at VSYNC_US - (last render time) - RENDER_MARGIN_US after the previous frame.
#define RENDER_MARGIN_US 2000    // [1000..4000] (2000) smaller = fresher picture but risk of missing vsync
                                 // (dt jumps to ~2x 14270); larger = safer.
#define DMA_COUNT   0x0FFFFFFFu  // do not edit: length of the endless ADC DMA transfer

// ---- 6. Capture and memory (structure; do not edit unless you know why) ----------------
#define ADC_SLOTS      4         // ADC channels in round-robin (X, Y, Z, unused)
#define CAPTURE_DEPTH  8192      // DMA ring buffer in 16-bit words (power of 2); = 2^(CAPTURE_RING_BITS-1)
#define CAPTURE_RING_BITS 14     // ring size in bytes as power of 2 (2^14 = 16 KB); with the depth above gives ~6 ms of headroom
#define CAP_MASK       (CAPTURE_DEPTH - 1)

// History of processed points. HIST_N must exceed the window (~6510 samples at 125 MHz ADC clock)
// by at least ~50, otherwise the end of the picture is lost. It costs 4 bytes each of RAM.
#define HIST_MARGIN 24    // HIST_N - HIST_MARGIN = largest window; 24 is enough, the reader in render() is always ahead of the writer
#define HIST_N     6600   // [window+HIST_MARGIN .. ]; window ~6520 -> max window = HIST_N - HIST_MARGIN = 6576
// First HIST_A entries live in .data to fill the gap before the 16 KB-aligned DMA ring.
// If the linker reports "RAM overflowed by ~15 KB", .data has grown beyond 0x20004000:
// lower HIST_A (about 1 per 4 bytes of excess). Does not change behaviour, only memory layout.
#define HIST_A     2020   // [600..2600] (2020) fills the 2.7 KB gap that was left between .data and the 16 KB aligned DMA ring (see .map: .data ends at 0x20003560)

static uint16_t cap[CAPTURE_DEPTH] __attribute__((aligned(CAPTURE_DEPTH*2)));
// packed point: x(14 bits, Q4 px + 2048) | y(13 bits, Q4 px + 2048) << 14 | brightness/2 (5 bits) << 27
// Non-zero initializer forces hist_a into .data, which uses the free gap below the 16K-aligned .bss
static uint32_t hist_a[HIST_A] __attribute__((section(".data.hist_a"))) = { 1 };
static uint32_t hist_b[HIST_N - HIST_A];
static inline uint32_t hist_get(uint32_t i) { return i < HIST_A ? hist_a[i] : hist_b[i - HIST_A]; }
static inline void hist_set(uint32_t i, uint32_t v) { if (i < HIST_A) hist_a[i] = v; else hist_b[i - HIST_A] = v; }
static uint32_t hist_head, hist_count;
static float win_f;                // set in main (zero-init keeps it in .bss)
static uint32_t win_samples;

static uint dma_cap, chan32;
static uint32_t tail;
static uint32_t render_peak = 3000;
static uint32_t overruns, fifo_over, frames, render_us, frame_dt, last_copy, last_ovr;

static int mx1, mx2, my1, my2;                    // previous raw X/Y for the median
static inline int med3(int a, int b, int c)
{
	if (a > b) { int t = a; a = b; b = t; }
	if (b > c) b = c;
	return a > b ? a : b;
}
static int hxs, hys;                              // hysteresis state (last accepted X/Y)
static int fx, fy;                                // XY filter state, Q4 raw
static int fx0, fy0, rz0;
static bool have_prev;

static uint32_t samples_total, last_samples;   // monotonic sample counter used for the window calibration
static uint32_t st_n, st_minx=4095, st_maxx, st_miny=4095, st_maxy, st_minz=4095, st_maxz;

static void capture_start()
{
	dma_channel_abort(dma_cap);
	adc_run(false);
	adc_fifo_drain();
	hw_clear_bits(&adc_hw->fcs, ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS);
	adc_select_input(0);

	dma_channel_config c = dma_channel_get_default_config(dma_cap);
	channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
	channel_config_set_read_increment(&c, false);
	channel_config_set_write_increment(&c, true);
	channel_config_set_ring(&c, true, CAPTURE_RING_BITS);
	channel_config_set_dreq(&c, DREQ_ADC);
	channel_config_set_high_priority(&c, true);
	dma_channel_configure(dma_cap, &c, cap, &adc_hw->fifo, DMA_COUNT, true);

	tail = 0;
	have_prev = false;
	hist_head = 0; hist_count = 0;          // drop the old points: no frame mixed from old and new data
	adc_run(true);
}

static inline uint32_t cap_head()
{
	uint32_t w = dma_hw->ch[dma_cap].write_addr;
	return (((w - (uint32_t)cap) >> 1) & CAP_MASK) & ~(uint32_t)(ADC_SLOTS-1);
}

// ---- stage 1: raw ADC cycles -> history of (x, y, brightness) at Z time ----
static void FASTCODE NOFLASH (process_available)()
{
	uint32_t head = cap_head();
	uint32_t avail = (head - tail) & CAP_MASK;
	if (avail > CAPTURE_DEPTH - 512) {
		overruns++;
		tail = ((head - CAPTURE_DEPTH/2) & CAP_MASK) & ~(uint32_t)(ADC_SLOTS-1);   // keep the newest half of the ring instead of dropping everything
		have_prev = false;
		return;
	}

	while (tail != head) {
		int rx = cap[tail], ry = cap[(tail+1) & CAP_MASK], rz = cap[(tail+2) & CAP_MASK];
		tail = (tail + ADC_SLOTS) & CAP_MASK;

		st_n++; samples_total++;
		if (rx < (int)st_minx) st_minx = rx;
		if (rx > (int)st_maxx) st_maxx = rx;
		if (ry < (int)st_miny) st_miny = ry;
		if (ry > (int)st_maxy) st_maxy = ry;
		if (rz < (int)st_minz) st_minz = rz;
		if (rz > (int)st_maxz) st_maxz = rz;

		int rxm = rx, rym = ry;
		if (MED_X) rxm = med3(mx2, mx1, rx);
		if (MED_Y) rym = med3(my2, my1, ry);
		mx2 = mx1; mx1 = rx; my2 = my1; my1 = ry;
		if (X_HYST) { int d = rxm - hxs; if (d > X_HYST || d < -X_HYST) hxs = rxm; rxm = hxs; }
		if (Y_HYST) { int d = rym - hys; if (d > Y_HYST || d < -Y_HYST) hys = rym; rym = hys; }
		fx += ((rxm << 4) - fx) >> FILT_SHIFT;
		fy += ((rym << 4) - fy) >> FILT_SHIFT;

		if (have_prev) {
			// interpolate XY to the moment Z (of the previous cycle) was sampled
			int xq = fx0 + (((fx - fx0) * WX) >> 4);
			int yq = fy0 + (((fy - fy0) * WY) >> 4);
			int z  = rz0;

			int pxq = ((xq * X_MUL) >> 8) - (X_OFF << 4);
			int pyq = ((yq * Y_MUL) >> 8) - (Y_OFF << 4);
			if (pxq < -2048) pxq = -2048; else if (pxq > 14335) pxq = 14335;
			if (pyq < -2048) pyq = -2048; else if (pyq > 6143)  pyq = 6143;

			int a = z > Z_BLACK ? ((z - Z_BLACK) >> Z_SHIFT) : 0;
			if (a > 63) a = 63;

			hist_set(hist_head, (uint32_t)(pxq + 2048) | ((uint32_t)(pyq + 2048) << 14) | ((uint32_t)(a >> 1) << 27));
			if (++hist_head >= HIST_N) hist_head = 0;
			if (hist_count < HIST_N) hist_count++;
		}
		fx0 = fx; fy0 = fy; rz0 = rz;
		have_prev = true;
	}
}

// ======================= encoder + on-screen menu =======================
#define ENC_A_PIN   2
#define ENC_B_PIN   3
#define ENC_SW_PIN  4
#define ENC_COUNTS_PER_DETENT 4     // 4 for most encoders (4 transitions per click), 2 for some
#define ENC_DIR     1               // 1 or -1: flips rotation direction
#define LONG_PRESS_US 600000        // long press = open/close the menu
#define BTN_DEBOUNCE_US 20000

struct Param { const char* name; int* v; int def, lo, hi, step; };
static const Param params[] = {
	{"x_mul", &p_xmul, 85, 20, 255, 1},
	{"y_mul", &p_ymul, 51, 10, 160, 1},
	{"x_off", &p_xoff, 320, 0, 1000, 1},
	{"y_off", &p_yoff, 265, 0, 1000, 1},
	{"filt_shift", &p_filt, 1, 0, 3, 1},
	{"med_x", &p_medx, 1, 0, 1, 1},
	{"med_y", &p_medy, 1, 0, 1, 1},
	{"x_hyst", &p_xhyst, 2, 0, 4, 1},
	{"y_hyst", &p_yhyst, 2, 0, 4, 1},
	{"wx_base", &p_wxb, 24, 0, 48, 1},
	{"wy_base", &p_wyb, 20, 0, 48, 1},
	{"z_black", &p_zblack, 512, 0, 3000, 16},
	{"z_shift", &p_zshift, 4, 2, 7, 1},
	{"z_min_on", &p_zmin, 3, 0, 20, 1},
	{"draw_lines", &p_lines, 1, 0, 1, 1},
	{"max_jump", &p_jump, 10, 2, 16, 1},
	{"persist_k", &p_persist, 8, 0, 15, 1},
	{"bloom_w", &p_bloom, 4, 0, 8, 1},
	{"snap", &p_snap, 0, 0, 1, 1},
	{"debug", &p_debug, 1, 0, 1, 1},        // 1 = show the info lines at the top
	{"palette", &p_pal, 0, 0, 2, 1},        // 0 white, 1 amber, 2 green
	{"speed_comp", &p_scomp, 16, 0, 16, 1},
	{"speed_ref", &p_sref, 2, 1, 6, 1},
};
#define NPAR   ((int)(sizeof(params)/sizeof(params[0])))
#define NITEMS (NPAR + 2)           // NPAR = "save to flash", NPAR+1 = "reset all"

static void params_reset() { for (int i = 0; i < NPAR; i++) *params[i].v = params[i].def; }

// ---- saving parameters to flash (last 4 KB sector of a 4 MB flash) ----
#define SAVE_FLASH_OFFS   (4*1024*1024 - FLASH_SECTOR_SIZE)   // offset from start of flash; change if your Pico 2 has other flash size
#define SAVE_MAGIC        0x53545856u                         // "STXV"
static int save_state;                                        // 0 = nothing, 1 = saved, 2 = error

static uint32_t save_crc(const uint32_t* w, int n)
{
	uint32_t c = 0x811C9DC5u;                                 // FNV-1a over words
	for (int i = 0; i < n; i++) { c ^= w[i]; c *= 16777619u; }
	return c;
}

// layout: [0]=magic, [1]=NPAR, [2..2+NPAR-1]=values, [2+NPAR]=crc
static void params_load()
{
	const uint32_t* f = (const uint32_t*)(XIP_BASE + SAVE_FLASH_OFFS);
	if (f[0] != SAVE_MAGIC || f[1] != (uint32_t)NPAR) return;
	if (save_crc(f, 2 + NPAR) != f[2 + NPAR]) return;
	for (int i = 0; i < NPAR; i++) {
		int v = (int)f[2 + i];
		if (v < params[i].lo) v = params[i].lo;
		if (v > params[i].hi) v = params[i].hi;
		*params[i].v = v;
	}
}

static bool video_ready;                                   // set after the video mode is started

// Brightness 0..63 -> colour. Entries 64..255 (text colours) stay as they are.
static void palette_build()
{
	for (int i = 0; i < 64; i++) {
		float f = sqrtf(i / 63.0f);                           // gamma-boosted
		int r, g, b;
		if (p_pal == 1)      { r = (int)(f * 31); g = (int)(f * 0.62f * 63); b = 0; }          // amber
		else if (p_pal == 2) { r = 0;             g = (int)(f * 63);         b = (int)(f * 3); }  // green phosphor
		else                 { r = (int)(f * 31); g = (int)(f * 63);         b = r; }          // white
		MyPal[i] = (r << 11) | (g << 5) | b;
	}
	if (video_ready) {                                        // driver keeps its own converted copy (VGA format) -> refresh it
		sDispHstxVSlot* slot = &DispHstxVMode.strip[0].slot[0];
		if (slot->palvga && slot->pal == MyPal)
			DispHstxVgaPal2((u32*)slot->palvga, MyPal, slot->vcolor.palnum);   // all entries (the buffer holds 2 dither tables of palnum entries)
	}
}

static void __attribute__((noinline)) params_save()
{
	// scratch page in RAM: the last 256 bytes of Box (redrawn by the next frame anyway), saves 256 B of .bss
	uint32_t* page = (uint32_t*)&Box[WWIDTH*HHEIGHT - FLASH_PAGE_SIZE];
	memset(page, 0xFF, FLASH_PAGE_SIZE);
	page[0] = SAVE_MAGIC;
	page[1] = (uint32_t)NPAR;
	for (int i = 0; i < NPAR; i++) page[2 + i] = (uint32_t)*params[i].v;
	page[2 + NPAR] = save_crc(page, 2 + NPAR);

	// Core 1 (HSTX video driver) runs only from RAM, so only core 0 interrupts must be off during the write.
	uint32_t irq = save_and_disable_interrupts();
	flash_range_erase(SAVE_FLASH_OFFS, FLASH_SECTOR_SIZE);
	flash_range_program(SAVE_FLASH_OFFS, (const uint8_t*)page, FLASH_PAGE_SIZE);
	restore_interrupts(irq);

	const uint32_t* f = (const uint32_t*)(XIP_BASE + SAVE_FLASH_OFFS);   // verify
	save_state = (f[0] == SAVE_MAGIC && save_crc(f, 2 + NPAR) == f[2 + NPAR]) ? 1 : 2;
	memset(page, 0, FLASH_PAGE_SIZE);                       // clear the scratch page in Box (it is visible as pixels)
	capture_start();                                        // erase/program took ~50-100 ms: the ADC FIFO/ring overflowed
}

static int enc_detents, enc_acc, enc_prev;
static bool btn_down, btn_long_fired, btn_short_ev, btn_long_ev;
static uint32_t btn_t0;
static bool menu_open, menu_edit, menu_dirty, menu_was_open;
#define MENU_X0 8            // menu rectangle in pixels (x multiple of 4): it is not overwritten by the image copy
#define MENU_X1 188
#define MENU_Y0 26
#define MENU_Y1 (50 + NITEMS*10 + 2)   // rows are at y = 50 + i*10, 8 px high; follows the number of menu items
static int menu_sel;

static void enc_init()
{
	const int pins[3] = { ENC_A_PIN, ENC_B_PIN, ENC_SW_PIN };
	for (int i = 0; i < 3; i++) { gpio_init(pins[i]); gpio_set_dir(pins[i], GPIO_IN); gpio_pull_up(pins[i]); }
	uint32_t g = gpio_get_all();
	enc_prev = (((g >> ENC_A_PIN) & 1) << 1) | ((g >> ENC_B_PIN) & 1);
}

// call often (main loop and inside render)
static void enc_poll()
{
	static const int8_t tbl[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };
	uint32_t g = gpio_get_all();
	int cur = (((g >> ENC_A_PIN) & 1) << 1) | ((g >> ENC_B_PIN) & 1);
	if (cur != enc_prev) {
		enc_acc += tbl[(enc_prev << 2) | cur] * ENC_DIR;
		enc_prev = cur;
		if (enc_acc >= ENC_COUNTS_PER_DETENT) { enc_detents++; enc_acc = 0; }
		else if (enc_acc <= -ENC_COUNTS_PER_DETENT) { enc_detents--; enc_acc = 0; }
	}

	bool down = !((g >> ENC_SW_PIN) & 1);
	uint32_t now = time_us_32();
	if (down && !btn_down) {
		btn_down = true; btn_t0 = now; btn_long_fired = false;
	} else if (down && btn_down) {
		if (!btn_long_fired && (uint32_t)(now - btn_t0) >= LONG_PRESS_US) { btn_long_fired = true; btn_long_ev = true; }
	} else if (!down && btn_down) {
		btn_down = false;
		if (!btn_long_fired && (uint32_t)(now - btn_t0) >= BTN_DEBOUNCE_US) btn_short_ev = true;
	}
}

// once per display frame
static void dma_copy(const void* src, void* dst, uint32_t bytes)
{
	dma_channel_set_read_addr(chan32, src, false);
	dma_channel_set_write_addr(chan32, dst, false);
	dma_channel_set_trans_count(chan32, bytes >> 2, true);
	dma_channel_wait_for_finish_blocking(chan32);
}

// Box -> FBuf. While the menu is open its rectangle is skipped, so the menu text stays in FBuf
// and has to be redrawn only when something changes.
static void present()
{
	if (!menu_open) {
		dma_copy(Box, FBuf, WWIDTH*HHEIGHT);
		menu_was_open = false;
		return;
	}
	menu_was_open = true;
	dma_copy(Box, FBuf, MENU_Y0*WWIDTH);
	for (int y = MENU_Y0; y < MENU_Y1; y++) {
		u8* sb = &Box[y*WWIDTH];
		u8* db = &FBuf[y*WWIDTH];
		dma_copy(sb, db, MENU_X0);
		dma_copy(sb + MENU_X1, db + MENU_X1, WWIDTH - MENU_X1);
	}
	dma_copy(&Box[MENU_Y1*WWIDTH], &FBuf[MENU_Y1*WWIDTH], (HHEIGHT - MENU_Y1)*WWIDTH);
}

static void __attribute__((noinline)) menu_update()
{
	int d = enc_detents; enc_detents = 0;
	if (btn_long_ev) { btn_long_ev = false; menu_open = !menu_open; menu_edit = false; btn_short_ev = false; menu_dirty = true; return; }
	if (!menu_open) { btn_short_ev = false; return; }

	if (btn_short_ev) {
		btn_short_ev = false;
		menu_dirty = true;
		if (menu_sel == NPAR) params_save();
		else if (menu_sel == NPAR + 1) { params_reset(); save_state = 0; palette_build(); }
		else menu_edit = !menu_edit;
	}
	if (d) {
		menu_dirty = true;
		save_state = 0;
		if (menu_edit) {
			const Param& p = params[menu_sel];
			int ad = d < 0 ? -d : d;
			int mult = ad >= 6 ? 10 : (ad >= 3 ? 4 : 1);          // faster rotation = bigger steps
			int v = *p.v + d * p.step * mult;
			if (v < p.lo) v = p.lo;
			if (v > p.hi) v = p.hi;
			*p.v = v;
			if (p.v == &p_pal) palette_build();                  // applied at once if the driver reads MyPal live, otherwise after save + restart
		} else {
			menu_sel = ((menu_sel + d) % NITEMS + NITEMS) % NITEMS;
		}
	}
}

static void __attribute__((noinline)) menu_draw()
{
	if (!menu_open || !menu_dirty) return;
	menu_dirty = false;
	char buf[48];
	for (int y = MENU_Y0; y < MENU_Y1; y++) memset(&FBuf[y*WWIDTH + MENU_X0], 0, MENU_X1 - MENU_X0);   // black background
	pDrawCan->buf = FBuf;
	DrawTextBg("MENU: turn=select", 10, 28, COL_WHITE, COL_BLACK);
	DrawTextBg("click=edit, hold=close", 10, 38, COL_WHITE, COL_BLACK);
	for (int i = 0; i < NITEMS; i++) {
		bool sel = (i == menu_sel);
		if (i < NPAR) sprintf(buf, "%c %-10s %5d ", sel ? (menu_edit ? '*' : '>') : ' ', params[i].name, *params[i].v);
		else if (i == NPAR) sprintf(buf, "%c save to flash %s", sel ? '>' : ' ', save_state == 1 ? "OK   " : (save_state == 2 ? "ERROR" : "     "));
		else                sprintf(buf, "%c reset all        ", sel ? '>' : ' ');
		if (sel) DrawTextBg(buf, 10, 50 + i * 10, COL_BLACK, COL_WHITE);
		else     DrawTextBg(buf, 10, 50 + i * 10, COL_WHITE, COL_BLACK);
		process_available();
	}
	pDrawCan->buf = Box;
}

// ---- stage 2: drawing ----
static inline void addpix(int x, int y, int v)
{
	if ((unsigned)x >= WWIDTH || (unsigned)y >= HHEIGHT || v <= 0) return;
	u8* p = &Box[y*WWIDTH + x];
	int s = *p + v;
	*p = s > 63 ? 63 : s;
}

// bilinear splat of a point given in Q4 pixel coordinates
static inline void addp(u8* p, int v)             // no bounds check, v >= 0
{
	int t = *p + v;
	*p = t > 63 ? 63 : t;
}

static inline void splat(int xq, int yq, int a)
{
	if (SNAP) { xq = (xq + 8) & ~15; yq = (yq + 8) & ~15; }          // whole pixel only
	int xi = xq >> 4, yi = yq >> 4;
	int fxp = xq & 15, fyp = yq & 15;
	int gx = 16 - fxp, gy = 16 - fyp;
	int v00 = (a * gx  * gy  * PGAIN + SPLAT_RND) >> SPLAT_SH;
	int v01 = (a * fxp * gy  * PGAIN + SPLAT_RND) >> SPLAT_SH;
	int v10 = (a * gx  * fyp * PGAIN + SPLAT_RND) >> SPLAT_SH;
	int v11 = (a * fxp * fyp * PGAIN + SPLAT_RND) >> SPLAT_SH;
	int h = BLOOM_W ? ((a * PGAIN * BLOOM_W) >> 8) : 0;
	int cx = (xq + 8) >> 4, cy = (yq + 8) >> 4;

	if ((unsigned)(xi - 1) < (unsigned)(WWIDTH - 3) && (unsigned)(yi - 1) < (unsigned)(HHEIGHT - 3)) {
		// fast path: the point and its glow are fully inside the screen, no per-pixel checks
		u8* p = &Box[yi*WWIDTH + xi];
		addp(p, v00); addp(p + 1, v01); addp(p + WWIDTH, v10); addp(p + WWIDTH + 1, v11);
		if (h) {
			u8* c = &Box[cy*WWIDTH + cx];
			addp(c - 1, h); addp(c + 1, h); addp(c - WWIDTH, h); addp(c + WWIDTH, h);
		}
	} else {
		addpix(xi,     yi,     v00);
		addpix(xi + 1, yi,     v01);
		addpix(xi,     yi + 1, v10);
		addpix(xi + 1, yi + 1, v11);
		if (h) {
			addpix(cx - 1, cy, h); addpix(cx + 1, cy, h);
			addpix(cx, cy - 1, h); addpix(cx, cy + 1, h);
		}
	}
}

// line from (x0,y0) exclusive to (x1,y1) inclusive, Q4 coordinates
static void FASTCODE NOFLASH (seg)(int x0, int y0, int x1, int y1, int a)
{
	int dx = x1 - x0, dy = y1 - y0;
	int adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
	int n = (adx > ady ? adx : ady) >> 4;
	if (n == 0) { splat(x1, y1, a); return; }
	int sx = (dx << 4) / n, sy = (dy << 4) / n;
	if (SPEED_COMP && n > SPEED_REF) {
		int f256 = (SPEED_REF << 8) / n;                         // 256 = slow beam, -> 0 for fast beam
		a = (a * ((16 - SPEED_COMP) * 256 + SPEED_COMP * f256)) >> 12;
		if (a <= 0) return;
	}
	int x = x0 << 4, y = y0 << 4;
	for (int i = 0; i < n; i++) {
		x += sx; y += sy;
		splat(x >> 4, y >> 4, a);
	}
}

// Render exactly one Vectrex period (last WIN_SAMPLES points) from scratch.
static void FASTCODE NOFLASH (render)()
{
	if (PERSIST_K > 0) {
		// previous frame * K/16 (floor), 4 pixels per word; pixel values are 0..63
		uint32_t* bp = (uint32_t*)Box;
		const uint32_t n = (WWIDTH*HHEIGHT) / 4;
		const uint32_t k = PERSIST_K;
		if (k == 8) {                                  // exactly p/2, one shift per word
			for (uint32_t i = 0; i < n; i++) bp[i] = (bp[i] >> 1) & 0x7F7F7F7Fu;
		} else {
			for (uint32_t i = 0; i < n; i++) {
				uint32_t p = bp[i];
				uint32_t e = (((p & 0x00FF00FFu) * k) >> 4) & 0x00FF00FFu;
				uint32_t o = ((((p >> 8) & 0x00FF00FFu) * k) >> 4) & 0x00FF00FFu;
				bp[i] = e | (o << 8);
			}
		}
	} else {
		memset(Box, 0, WWIDTH*HHEIGHT);
	}

	uint32_t cnt = hist_count < win_samples ? hist_count : win_samples;
	uint32_t idx = (hist_head + HIST_N - cnt) % HIST_N;
	bool pon = false;
	int px = 0, py = 0, pa = 0;

	for (uint32_t k = 0; k < cnt; k++) {
		if ((k & 255) == 255) { process_available(); enc_poll(); }   // keep draining the ADC ring while rendering
		uint32_t h = hist_get(idx);
		int x = (int)(h & 0x3FFF) - 2048;
		int y = (int)((h >> 14) & 0x1FFF) - 2048;
		int a5 = h >> 27;
		int a = a5 ? ((a5 << 1) | 1) : 0;
		if (++idx >= HIST_N) idx = 0;

		if (a >= Z_MIN_ON) {
			int dx = x - px, dy = y - py;
			bool near = dx > -(MAX_JUMP*16) && dx < (MAX_JUMP*16) && dy > -(MAX_JUMP*16) && dy < (MAX_JUMP*16);
			if (DRAW_LINES && pon && near) seg(px, py, x, y, a < pa ? a : pa);
			else splat(x, y, a);
			pon = true;
		} else {
			pon = false;
		}
		px = x; py = y; pa = a;
	}
}


int main()
{
	pll_init(pll_usb, 1, 1500 * MHZ, 6, 2);               // do not change: PLL_USB must stay at 125 MHz (video clock depends on it)
	uint32_t adc_clk_freq_hz = 125 * MHZ;                 // PLL_USB / 6 / 2
	clock_configure(clk_adc, 0, CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
	                adc_clk_freq_hz, adc_clk_freq_hz);

	// GPIO23 = SMPS PS pin on Pico 2: high forces PWM mode, less supply ripple on the ADC
	gpio_init(23);
	gpio_set_dir(23, GPIO_OUT);
	gpio_put(23, 1);

	gpio_init(LED_PIN);
	params_reset();
	params_load();
	enc_init();
	gpio_set_dir(LED_PIN, GPIO_OUT);

	sDispHstxVModeState* v = &DispHstxVMode;
	DispHstxVModeInitTime(v, &DispHstxVModeTimeList[vmodetime_640x350_fast]);
	memcpy(MyPal, DispHstxPal8b, 256*2);
	palette_build();
	int res = DispHstxVModeInitSimple(v, &DispHstxVModeTimeList[vmodetime_640x350_fast],
	                                  1, 1, DISPHSTX_FORMAT_8_PAL, FBuf, MyPal, NULL, -1);
	CHECK_ERR();
	DispHstxSelDispMode(DISPHSTX_DISPMODE_NONE, v);
	video_ready = true;

	adc_gpio_init(26); adc_gpio_init(27); adc_gpio_init(28); adc_gpio_init(29);
	adc_init();
	adc_set_round_robin(0x0F);
	adc_fifo_setup(true, true, 1, false, false);

	dma_cap = dma_claim_unused_channel(true);

	chan32 = dma_claim_unused_channel(true);
	dma_channel_config cfg32 = dma_channel_get_default_config(chan32);
	channel_config_set_read_increment(&cfg32, true);
	channel_config_set_write_increment(&cfg32, true);
	channel_config_set_transfer_data_size(&cfg32, DMA_SIZE_32);
	dma_channel_set_config(chan32, &cfg32, false);

	render_us = 3000; win_f = 6000.0f; win_samples = 6000;
	pDrawCan->buf = Box;
	capture_start();

	uint32_t tframe = time_us_32();
	while (true) {
		process_available();
		enc_poll();

		int32_t start_us = (int32_t)VSYNC_US - (int32_t)render_peak - RENDER_MARGIN_US;
		if (start_us < 1000) start_us = 1000;
		if ((uint32_t)(time_us_32() - tframe) >= (uint32_t)start_us) {
			uint32_t t0 = time_us_32();
			process_available();
			render();
			render_us = time_us_32() - t0;
			if (render_us > render_peak) render_peak = render_us;                       // peak budget: rises at once,
			else render_peak -= (render_peak - render_us) >> 4;                       // falls slowly (1/16 per frame)
			process_available();

			DispHstxWaitVSync();

			present();
			frames++;
			{
				uint32_t now = time_us_32();
				frame_dt = now - last_copy; last_copy = now;
				uint32_t dn = samples_total - last_samples;   // samples between the two copies (same interval as frame_dt)
				last_samples = samples_total;
				tframe = now;                                  // frame timing starts at the copy, menu/debug drawing counts in the budget
				if (frames > 4 && frame_dt > 5000 && frame_dt < 40000 && overruns == last_ovr && dn > 500) {
					float target = (float)dn * (float)VECTREX_FRAME_US / (float)frame_dt;
					win_f += (target - win_f) * (1.0f / 16.0f);
					float lim = (float)(HIST_N - HIST_MARGIN);
					uint32_t w = (uint32_t)(win_f > lim ? lim : (win_f < 1000.0f ? 1000.0f : win_f));
					win_samples = w;
				}
				last_ovr = overruns;
			}

			if ((dma_hw->ch[dma_cap].transfer_count & 0x0FFFFFFF) < 0x08000000)
				dma_hw->ch[dma_cap].transfer_count = DMA_COUNT;

			if (adc_hw->fcs & ADC_FCS_OVER_BITS) {
				fifo_over++;
				capture_start();
			}
#ifdef DBG_INFO
			if (p_debug) {
				char buf[80];
				pDrawCan->buf = FBuf;
				sprintf(buf, "ovr %u fifo %u n%u rt%u dt%u", (unsigned)overruns, (unsigned)fifo_over,
				        (unsigned)st_n, (unsigned)render_us, (unsigned)frame_dt);
				DrawTextBg(buf, 10, 4, COL_WHITE, COL_BLACK);
				sprintf(buf, "w%u tgt%u X%u-%u Y%u-%u Z%u-%u", (unsigned)win_samples, (unsigned)win_f, (unsigned)st_minx, (unsigned)st_maxx,
				        (unsigned)st_miny, (unsigned)st_maxy, (unsigned)st_minz, (unsigned)st_maxz);
				DrawTextBg(buf, 10, 14, COL_WHITE, COL_BLACK);
				pDrawCan->buf = Box;
			}
#endif
			menu_update();
			menu_draw();
			st_n = 0; st_minx = st_miny = st_minz = 4095; st_maxx = st_maxy = st_maxz = 0;
		}
	}
}
