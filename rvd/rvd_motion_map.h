#ifndef RVD_MOTION_MAP_H
#define RVD_MOTION_MAP_H

#include <stdint.h>

/*
 * Turning the ISP's per-block motion map (HAL isp_read_motion_map: per block
 * the frames since it moved, 0 = moving now, 15 = still) into boxes. Pure
 * functions, so the host tests can drive them.
 */

#define RVD_MM_MAX_BOXES 8
#define RVD_MM_MAX_CELLS (160 * 128) /* 16x16 px blocks up to 5 MP */
#define RVD_MM_STILL 15

typedef struct {
	int x0, y0, x1, y1; /* inclusive, in the caller's output pixels */
	int blocks;	    /* moving blocks in the component */
} rvd_mm_box_t;

typedef struct {
	int threshold;	  /* moving = moved within this many frames (1..15) */
	int min_blocks;	  /* smaller components are not boxed */
	int gap;	  /* static blocks bridged when grouping (0 = 4-connected) */
	int block_w, block_h; /* frame pixels per block */
	int frame_w, frame_h; /* the last blocks may reach past the frame */
	int out_w, out_h; /* box coordinate space */
} rvd_mm_params_t;

/* Group the moving blocks of a cols x rows map into components, box the
 * largest RVD_MM_MAX_BOXES of at least min_blocks, drop boxes inside a bigger
 * one. Returns the box count; *moving gets every moving block. label and queue
 * are scratch of cols*rows entries. */
int rvd_motion_map_boxes(const uint8_t *map, int cols, int rows, const rvd_mm_params_t *p,
			 rvd_mm_box_t *boxes, int *moving, uint16_t *label, uint16_t *queue);

/* The moving/static bit of every block (row-major, MSB first, rows padded to a
 * byte), base64-encoded into out. Returns the string length, or -1 if out is
 * too small. Small enough for a raptorctl reply (144x81 -> 1944 chars). */
int rvd_motion_map_mask_b64(const uint8_t *map, int cols, int rows, int threshold, char *out,
			    int out_size);

#endif /* RVD_MOTION_MAP_H */
