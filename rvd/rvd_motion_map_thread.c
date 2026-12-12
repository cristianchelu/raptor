/*
 * rvd_motion_map_thread.c -- motion from the ISP's own per-block motion map
 *
 * On the T31 the ISP's 3D noise reducer decides per block and per frame
 * whether the scene moved, and the HAL can read those decisions
 * (isp_read_motion_map). This thread reads the map once per sub-stream frame
 * (the stream1 encoder thread bumps motion_map_seq), groups the moving blocks
 * into boxes (rvd_motion_map.c) and publishes them for the motion-map-*
 * control commands. It runs beside whatever [motion] algorithm is configured.
 *
 * [motion_map]
 *   enabled = false
 *   threshold = 128   block value below which a block is moving (1-256)
 *   min_blocks = 2    smaller components are not boxed
 *   gap = 1           static blocks bridged when grouping (0-4)
 *   hold_ms = 2000    motion stays true this long after the last box
 *   delay_ms = 24     read this long after the frame clock (0-199): the ISP
 *                     writes the map in a ~10 ms burst; 24 ms lands between
 *                     bursts on a T31 at 25 fps (0.4 % torn reads vs 25 % at 0)
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "rvd.h"

static int clampi(rss_config_t *cfg, const char *key, int def, int lo, int hi)
{
	int v = rss_config_get_int(cfg, "motion_map", key, def);
	if (v < lo || v > hi) {
		RSS_WARN("motion_map: %s = %d out of range %d..%d, using %d", key, v, lo, hi, def);
		v = def;
	}
	return v;
}

int rvd_motion_map_init(rvd_state_t *st)
{
	rss_config_t *cfg = st->cfg;
	if (!rss_config_get_bool(cfg, "motion_map", "enabled", false))
		return RSS_ERR;
	if (st->stream_count < 2) {
		RSS_WARN(
			"motion_map: needs the sub-stream (stream1) for its frame clock and boxes");
		return RSS_ERR;
	}
	rvd_mm_params_t *p = &st->mm.params;
	p->threshold = clampi(cfg, "threshold", 128, 1, 256);
	p->min_blocks = clampi(cfg, "min_blocks", 2, 1, RVD_MM_MAX_CELLS);
	p->gap = clampi(cfg, "gap", 1, 0, 4);
	st->mm.hold_ms = clampi(cfg, "hold_ms", 2000, 0, 600000);
	st->mm.delay_ms = clampi(cfg, "delay_ms", 24, 0, 199);
	pthread_mutex_init(&st->mm.lock, NULL);
	atomic_store(&st->mm.active, true);
	return RSS_OK;
}

void *rvd_motion_map_thread(void *arg)
{
	rvd_state_t *st = arg;
	rss_isp_motion_map_info_t info;
	int ret;

	/* the ISP sets the map up once streaming runs */
	for (int i = 0; (ret = RSS_HAL_CALL(st->ops, isp_get_motion_map_info, st->hal_ctx,
					    &info)) == -EAGAIN &&
			i < 100 && rss_running(st->running);
	     i++)
		usleep(100000);
	if (ret != 0) {
		RSS_WARN("motion_map: not available on this platform/ISP (%d)", ret);
		atomic_store(&st->mm.active, false);
		return NULL;
	}
	int n = info.cols * info.rows;
	if (n <= 0 || n > RVD_MM_MAX_CELLS) {
		RSS_ERROR("motion_map: bad geometry %dx%d", info.cols, info.rows);
		atomic_store(&st->mm.active, false);
		return NULL;
	}
	uint8_t *cur = calloc(1, (size_t)n);
	uint8_t *pub = calloc(1, (size_t)n);
	uint16_t *label = calloc((size_t)n, sizeof(uint16_t));
	uint16_t *queue = calloc((size_t)n, sizeof(uint16_t));
	if (!cur || !pub || !label || !queue) {
		free(cur);
		free(pub);
		free(label);
		free(queue);
		atomic_store(&st->mm.active, false);
		return NULL;
	}
	pthread_mutex_lock(&st->mm.lock);
	st->mm.info = info;
	st->mm.map = pub;
	pthread_mutex_unlock(&st->mm.lock);
	RSS_INFO("motion_map: %dx%d blocks of %dx%d px over %dx%d, read %d ms after each frame",
		 info.cols, info.rows, info.block_w, info.block_h, info.frame_w, info.frame_h,
		 st->mm.delay_ms);

	unsigned seq_seen = atomic_load(&st->mm.frame_seq);
	int64_t due = 0, last_read = rss_timestamp_us();
	while (rss_running(st->running) && atomic_load(&st->mm.active)) {
		usleep(2000);
		int64_t now = rss_timestamp_us();
		unsigned seq = atomic_load(&st->mm.frame_seq);
		if (seq != seq_seen) {
			seq_seen = seq;
			due = now + (int64_t)st->mm.delay_ms * 1000;
		} else if (now - last_read >= 200000) {
			due = now; /* the stream stalled: keep the map fresh anyway */
		}
		if (!due || now < due)
			continue;
		due = 0;
		last_read = now;

		struct timespec c0, c1;
		clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0);
		if (RSS_HAL_CALL(st->ops, isp_read_motion_map, st->hal_ctx, cur, n) != n)
			continue;
		pthread_mutex_lock(&st->mm.lock);
		st->mm.reads++;
		if (memcmp(cur, pub, (size_t)n) != 0) {
			memcpy(pub, cur, (size_t)n);
			rvd_mm_params_t p = st->mm.params;
			p.out_w = st->streams[1].enc_cfg.width;
			p.out_h = st->streams[1].enc_cfg.height;
			st->mm.count =
				rvd_motion_map_boxes(pub, info.cols, info.rows, &p, st->mm.box,
						     &st->mm.moving, label, queue);
			st->mm.out_w = p.out_w;
			st->mm.out_h = p.out_h;
			st->mm.update_ts = now;
			st->mm.updates++;
			if (st->mm.count > 0)
				st->mm.motion_ts = now;
		}
		st->mm.motion = st->mm.count > 0 ||
				(st->mm.motion_ts &&
				 now - st->mm.motion_ts <= (int64_t)st->mm.hold_ms * 1000);
		clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1);
		st->mm.busy_us +=
			(c1.tv_sec - c0.tv_sec) * 1000000LL + (c1.tv_nsec - c0.tv_nsec) / 1000;
		pthread_mutex_unlock(&st->mm.lock);
	}

	pthread_mutex_lock(&st->mm.lock);
	st->mm.map = NULL;
	pthread_mutex_unlock(&st->mm.lock);
	free(cur);
	free(pub);
	free(label);
	free(queue);
	return NULL;
}
