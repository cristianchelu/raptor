/*
 * test_motion_map.c -- boxes and the bit mask from the ISP motion map
 */

#include <string.h>

#include "greatest.h"
#include "../rvd/rvd_motion_map.h"

#define C 144
#define R 81

static uint8_t map[C * R];
static uint16_t lab[C * R], que[C * R];
static const rvd_mm_params_t P = {
	.threshold = 8, .min_blocks = 2, .gap = 1, .block_w = 16, .block_h = 16,
	.frame_w = 2304, .frame_h = 1296, .out_w = 640, .out_h = 360};

static void still(void)
{
	memset(map, RVD_MM_STILL, sizeof(map));
}

static void blob(int x0, int y0, int x1, int y1, uint8_t v)
{
	for (int y = y0; y <= y1; y++)
		for (int x = x0; x <= x1; x++)
			map[y * C + x] = v;
}

TEST a_still_map_has_no_boxes(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving = -1;
	still();
	ASSERT_EQ(0, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	ASSERT_EQ(0, moving);
	PASS();
}

TEST one_blob_is_one_box_in_output_pixels(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	still();
	blob(9, 18, 17, 26, 0); /* 9x9 blocks */
	ASSERT_EQ(1, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	ASSERT_EQ(81, moving);
	ASSERT_EQ(81, b[0].blocks);
	ASSERT_EQ(9 * 640 / C, b[0].x0);
	ASSERT_EQ(18 * 360 / R, b[0].y0);
	ASSERT_EQ(18 * 640 / C - 1, b[0].x1);
	ASSERT_EQ(27 * 360 / R - 1, b[0].y1);
	PASS();
}

TEST a_coarse_grid_past_the_frame_is_held_to_it(void)
{
	/* the night grid: 72x41 blocks of 32x32 px, 1312 rows of pixels for 1296 */
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	rvd_mm_params_t p = P;
	int moving;
	p.block_w = p.block_h = 32;
	memset(map, RVD_MM_STILL, sizeof(map));
	for (int y = 20; y < 41; y++)
		for (int x = 36; x < 72; x++)
			map[y * 72 + x] = 0;
	ASSERT_EQ(1, rvd_motion_map_boxes(map, 72, 41, &p, b, &moving, lab, que));
	ASSERT_EQ(320, b[0].x0);
	ASSERT_EQ(639, b[0].x1);
	ASSERT_EQ(640 * 360 / 1296, b[0].y0);
	ASSERT_EQ(359, b[0].y1);
	PASS();
}

TEST the_threshold_decides_moving(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	still();
	blob(0, 0, 3, 3, 8); /* moved 8 frames ago: not within 8 */
	ASSERT_EQ(0, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	blob(0, 0, 3, 3, 7);
	ASSERT_EQ(1, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	PASS();
}

TEST a_one_block_gap_is_bridged_and_gap_zero_is_not(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	rvd_mm_params_t p0 = P;
	p0.gap = 0;
	still();
	blob(10, 10, 12, 12, 0);
	blob(14, 10, 16, 12, 0); /* column 13 static */
	ASSERT_EQ(1, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	ASSERT_EQ(18, b[0].blocks);
	ASSERT_EQ(2, rvd_motion_map_boxes(map, C, R, &p0, b, &moving, lab, que));
	PASS();
}

TEST lone_blocks_count_as_moving_but_are_not_boxed(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	still();
	map[5 * C + 5] = 0;
	map[40 * C + 60] = 0;
	ASSERT_EQ(0, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	ASSERT_EQ(2, moving);
	PASS();
}

TEST a_box_inside_a_bigger_one_is_dropped(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	still();
	/* a ring with a separate blob in its hole */
	blob(20, 20, 40, 21, 0);
	blob(20, 38, 40, 39, 0);
	blob(20, 22, 21, 37, 0);
	blob(39, 22, 40, 37, 0);
	blob(29, 29, 31, 31, 0);
	ASSERT_EQ(1, rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que));
	ASSERT_EQ(moving - 9, b[0].blocks);
	PASS();
}

TEST only_the_largest_boxes_are_kept(void)
{
	rvd_mm_box_t b[RVD_MM_MAX_BOXES];
	int moving;
	still();
	/* 12 separate blobs of growing size along the top */
	for (int i = 0; i < 12; i++)
		blob(i * 6, 0, i * 6 + (i % 4), 1 + i / 4, 0);
	int n = rvd_motion_map_boxes(map, C, R, &P, b, &moving, lab, que);
	ASSERT_EQ(RVD_MM_MAX_BOXES, n);
	int smallest = 1 << 30;
	for (int i = 0; i < n; i++)
		if (b[i].blocks < smallest)
			smallest = b[i].blocks;
	ASSERT(smallest >= 4); /* the 2- and 3-block blobs lost their slots */
	PASS();
}

TEST the_mask_is_base64_of_row_padded_bits(void)
{
	uint8_t m[10 * 2];
	char out[64];
	memset(m, RVD_MM_STILL, sizeof(m));
	m[0] = 0;      /* row 0, col 0 */
	m[10 + 9] = 0; /* row 1, col 9 */
	/* rows of 10 bits -> 2 bytes each: 80 00 | 00 40 -> base64 "gAAAQA==" */
	ASSERT_EQ(8, rvd_motion_map_mask_b64(m, 10, 2, 8, out, sizeof(out)));
	ASSERT_STR_EQ("gAAAQA==", out);
	ASSERT_EQ(-1, rvd_motion_map_mask_b64(m, 10, 2, 8, out, 8));
	PASS();
}

TEST a_full_size_mask_fits_a_raptorctl_reply(void)
{
	char out[2048];
	still();
	ASSERT_EQ(1944, rvd_motion_map_mask_b64(map, C, R, 8, out, sizeof(out)));
	PASS();
}

SUITE(motion_map_suite)
{
	RUN_TEST(a_still_map_has_no_boxes);
	RUN_TEST(one_blob_is_one_box_in_output_pixels);
	RUN_TEST(a_coarse_grid_past_the_frame_is_held_to_it);
	RUN_TEST(the_threshold_decides_moving);
	RUN_TEST(a_one_block_gap_is_bridged_and_gap_zero_is_not);
	RUN_TEST(lone_blocks_count_as_moving_but_are_not_boxed);
	RUN_TEST(a_box_inside_a_bigger_one_is_dropped);
	RUN_TEST(only_the_largest_boxes_are_kept);
	RUN_TEST(the_mask_is_base64_of_row_padded_bits);
	RUN_TEST(a_full_size_mask_fits_a_raptorctl_reply);
}
