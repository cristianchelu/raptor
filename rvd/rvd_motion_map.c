/*
 * rvd_motion_map.c -- boxes from the ISP's per-block motion map
 */

#include <string.h>

#include "rvd_motion_map.h"

/* a block edge in output pixels, held to the frame */
static int edge(int block, int block_px, int frame_px, int out_px)
{
	int e = block * block_px;
	return (e < frame_px ? e : frame_px) * out_px / frame_px;
}

int rvd_motion_map_boxes(const uint8_t *map, int cols, int rows, const rvd_mm_params_t *p,
			 rvd_mm_box_t *boxes, int *moving, uint16_t *label, uint16_t *queue)
{
	int n = cols * rows;
	int count = 0, next = 0, rad = p->gap + 1;
	*moving = 0;
	if (cols <= 0 || rows <= 0 || n > RVD_MM_MAX_CELLS || p->frame_w <= 0 || p->frame_h <= 0)
		return 0;
	memset(label, 0, sizeof(*label) * (size_t)n);

	for (int i = 0; i < n; i++) {
		if (map[i] >= p->threshold || label[i])
			continue;
		int head = 0, tail = 0, sz = 0;
		int c0 = cols, c1 = -1, r0 = rows, r1 = -1;
		label[i] = (uint16_t)++next;
		queue[tail++] = (uint16_t)i;
		while (head < tail) {
			int k = queue[head++], y = k / cols, x = k % cols;
			sz++;
			if (x < c0)
				c0 = x;
			if (x > c1)
				c1 = x;
			if (y < r0)
				r0 = y;
			if (y > r1)
				r1 = y;
			for (int dy = -rad; dy <= rad; dy++) {
				int yy = y + dy;
				if (yy < 0 || yy >= rows)
					continue;
				for (int dx = -rad; dx <= rad; dx++) {
					int xx = x + dx;
					if (xx < 0 || xx >= cols || (!dx && !dy))
						continue;
					if (rad == 1 && dx && dy)
						continue; /* gap 0: 4-connected */
					int q = yy * cols + xx;
					if (!label[q] && map[q] < p->threshold) {
						label[q] = (uint16_t)next;
						queue[tail++] = (uint16_t)q;
					}
				}
			}
		}
		*moving += sz;
		if (sz < p->min_blocks)
			continue;

		/* keep the largest RVD_MM_MAX_BOXES */
		int slot = count < RVD_MM_MAX_BOXES ? count++ : -1;
		if (slot < 0) {
			int small = 0;
			for (int j = 1; j < RVD_MM_MAX_BOXES; j++)
				if (boxes[j].blocks < boxes[small].blocks)
					small = j;
			if (boxes[small].blocks >= sz)
				continue;
			slot = small;
		}
		boxes[slot].blocks = sz;
		boxes[slot].x0 = edge(c0, p->block_w, p->frame_w, p->out_w);
		boxes[slot].y0 = edge(r0, p->block_h, p->frame_h, p->out_h);
		boxes[slot].x1 = edge(c1 + 1, p->block_w, p->frame_w, p->out_w) - 1;
		boxes[slot].y1 = edge(r1 + 1, p->block_h, p->frame_h, p->out_h) - 1;
	}

	/* a box inside a bigger one is a fragment of the same object */
	for (int i = 0; i < count; i++) {
		for (int j = 0; j < count; j++) {
			if (i == j || boxes[j].blocks < boxes[i].blocks)
				continue;
			if (boxes[i].x0 >= boxes[j].x0 && boxes[i].x1 <= boxes[j].x1 &&
			    boxes[i].y0 >= boxes[j].y0 && boxes[i].y1 <= boxes[j].y1) {
				boxes[i] = boxes[--count];
				i--;
				break;
			}
		}
	}
	return count;
}

int rvd_motion_map_mask_b64(const uint8_t *map, int cols, int rows, int threshold, char *out,
			    int out_size)
{
	static const char b64[] =
		"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	int row_bytes = (cols + 7) / 8;
	int nbytes = row_bytes * rows;
	int need = (nbytes + 2) / 3 * 4 + 1;
	if (cols <= 0 || rows <= 0 || out_size < need)
		return -1;

	int o = 0;
	uint32_t acc = 0;
	int nacc = 0;
	for (int b = 0; b < nbytes; b++) {
		int r = b / row_bytes, c0 = (b % row_bytes) * 8;
		uint8_t v = 0;
		for (int k = 0; k < 8; k++) {
			int c = c0 + k;
			if (c < cols && map[r * cols + c] < threshold)
				v |= (uint8_t)(0x80 >> k);
		}
		acc = (acc << 8) | v;
		if (++nacc == 3) {
			out[o++] = b64[(acc >> 18) & 63];
			out[o++] = b64[(acc >> 12) & 63];
			out[o++] = b64[(acc >> 6) & 63];
			out[o++] = b64[acc & 63];
			acc = 0;
			nacc = 0;
		}
	}
	if (nacc) {
		acc <<= 8 * (3 - nacc);
		out[o++] = b64[(acc >> 18) & 63];
		out[o++] = b64[(acc >> 12) & 63];
		out[o++] = nacc == 2 ? b64[(acc >> 6) & 63] : '=';
		out[o++] = '=';
	}
	out[o] = '\0';
	return o;
}
