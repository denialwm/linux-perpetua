/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Host-side touch processing for Synaptics TouchComm THP raw frames (0xc0).
 *
 * Kept self-contained with standard C types so the exact frame segmentation,
 * peak merging, edge compensation and slot tracking logic can also be tested
 * directly in host unit tests against synthetic and captured raw frames.
 */
#ifndef SYNA_TCM_THP_H
#define SYNA_TCM_THP_H

#define SYNA_TCM_THP_HEADER_SIZE	64
#define SYNA_TCM_THP_MAGIC_0		0xa5
#define SYNA_TCM_THP_MAGIC_1		0x5a
#define SYNA_TCM_THP_COLS_OFF		48
#define SYNA_TCM_THP_ROWS_OFF		49
#define SYNA_TCM_THP_MAX_DIM		128
#define SYNA_TCM_THP_MAX_SLOTS		16
#define SYNA_TCM_THP_MAX_BLOB_PEAKS	16

/*
 * Mutual-capacitance diff thresholds (signed 16-bit counts).
 * Idle noise stays within [-22, +28] and a planted finger peaks near 950.
 * Separate down/up thresholds provide hysteresis against contact chatter and
 * suppress hovering peel tails on lift-off. Border nodes see only half a
 * finger pad, so edge rows and columns use lower thresholds to preserve edge
 * gesture entry.
 */
#define SYNA_TCM_THP_NOISE_LEVEL	35
#define SYNA_TCM_THP_UP_LEVEL		220
#define SYNA_TCM_THP_DOWN_LEVEL		280
#define SYNA_TCM_THP_EDGE_UP_LEVEL	190
#define SYNA_TCM_THP_EDGE_DOWN_LEVEL	200
#define SYNA_TCM_THP_MIN_MASS		350

/*
 * Two 3x3 local maxima inside one connected blob belong to the same finger
 * unless the saddle between them drops below 70% of the smaller peak. This
 * prevents a flat saturated finger (~940-955 across 3x3 nodes) from splitting
 * into phantom contacts while still separating adjacent real fingers.
 */
#define SYNA_TCM_THP_SADDLE_PCT		70

/* Maximum reach (in nodes) around a peak when computing its centroid. */
#define SYNA_TCM_THP_BLOB_REACH		4
#define SYNA_TCM_THP_SPLIT_REACH	3

/*
 * Edge centroid expansion in the outermost 1-node border band (256 = 1.0x,
 * 510 = 1.99x). Compensates for missing off-screen nodes so touches reach
 * coordinates 0 and max_x/max_y cleanly.
 */
#define SYNA_TCM_THP_EDGE_GAIN		510

/* Moving micro-jitter deadzone when finger velocity is near zero. */
#define SYNA_TCM_THP_MOVE_DEADZONE	2

enum syna_tcm_thp_slot_state {
	SYNA_TCM_THP_INACTIVE = 0,
	SYNA_TCM_THP_PENDING,
	SYNA_TCM_THP_LOCKED,
	SYNA_TCM_THP_MOVING,
};

struct syna_tcm_thp_cand {
	int x;
	int y;
	int peak;
	int mass;
	unsigned char edge;
};

struct syna_tcm_thp_slot {
	enum syna_tcm_thp_slot_state state;
	int raw_x;
	int raw_y;
	int out_x;
	int out_y;
	int anchor_x;
	int anchor_y;
	int vx_q4;	/* smoothed velocity in 1/16 units per frame */
	int vy_q4;
	int peak_max;
	int mass_max;
	int prev_mass;
};

struct syna_tcm_thp_scratch {
	unsigned short *comp;
	unsigned short *queue;
	unsigned short *cells;
	unsigned short *vis;
	unsigned short vis_gen;
	unsigned int cap;
};

struct syna_tcm_thp_state {
	struct syna_tcm_thp_slot slots[SYNA_TCM_THP_MAX_SLOTS];
	struct syna_tcm_thp_cand cands[SYNA_TCM_THP_MAX_SLOTS];
	unsigned int max_slots;
};

static inline unsigned int syna_tcm_thp_le32(const unsigned char *p)
{
	return (unsigned int)p[0] |
	       ((unsigned int)p[1] << 8) |
	       ((unsigned int)p[2] << 16) |
	       ((unsigned int)p[3] << 24);
}

static inline int syna_tcm_thp_node(const unsigned char *nodes,
				    int rows, int cols, int row, int col)
{
	const unsigned char *p;
	unsigned short raw;

	if (row < 0 || row >= rows || col < 0 || col >= cols)
		return 0;

	p = &nodes[2 * (row * cols + col)];
	raw = (unsigned short)p[0] | ((unsigned short)p[1] << 8);
	return (short)raw;
}

static inline int syna_tcm_thp_is_edge(int row, int col, int rows, int cols)
{
	return row == 0 || row == rows - 1 || col == 0 || col == cols - 1;
}

static inline int syna_tcm_thp_div_round(int num, int den)
{
	if (den <= 0)
		return 0;
	if (num >= 0)
		return (num + den / 2) / den;
	return -((-num + den / 2) / den);
}

static inline int syna_tcm_thp_clamp(int v, int lo, int hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

/*
 * Validates a raw 0xc0 THP frame header and extracts grid dimensions.
 * Returns 0 on success or a negative errno on a short or corrupted frame.
 */
static inline int syna_tcm_thp_parse_header(const unsigned char *frame,
					    unsigned int len,
					    int *rows_out, int *cols_out)
{
	unsigned int rows, cols, need;
	unsigned int a0, a1, b0, b1;

	if (len < SYNA_TCM_THP_HEADER_SIZE)
		return -EINVAL;

	if (frame[0] != SYNA_TCM_THP_MAGIC_0 ||
	    frame[1] != SYNA_TCM_THP_MAGIC_1)
		return -EPROTO;

	/* Header bytes 4..11 and 12..19 carry a value and its bitwise inverse. */
	a0 = syna_tcm_thp_le32(&frame[4]);
	a1 = syna_tcm_thp_le32(&frame[8]);
	b0 = syna_tcm_thp_le32(&frame[12]);
	b1 = syna_tcm_thp_le32(&frame[16]);
	if ((a0 ^ b0) != 0xffffffffu || (a1 ^ b1) != 0xffffffffu)
		return -EBADMSG;

	cols = frame[SYNA_TCM_THP_COLS_OFF];
	rows = frame[SYNA_TCM_THP_ROWS_OFF];
	if (!rows || !cols ||
	    rows > SYNA_TCM_THP_MAX_DIM || cols > SYNA_TCM_THP_MAX_DIM)
		return -EINVAL;

	need = SYNA_TCM_THP_HEADER_SIZE + 2u * rows * cols;
	if (len < need)
		return -EMSGSIZE;

	*rows_out = (int)rows;
	*cols_out = (int)cols;
	return 0;
}

/*
 * Maps a position in 1/256 nodes (node centres at n * 256, physical edges at
 * -128 and nodes * 256 - 128) to 0..max, with border expansion in the outer
 * 1-node band to cancel missing-neighbour inward bias.
 */
static inline int syna_tcm_thp_scale(int pos_q8, int nodes, unsigned int max)
{
	int hi = (nodes - 1) * 256 - 128;
	int num, den;

	if (pos_q8 < 128)
		pos_q8 = 128 - ((128 - pos_q8) * SYNA_TCM_THP_EDGE_GAIN) / 256;
	else if (pos_q8 > hi)
		pos_q8 = hi + ((pos_q8 - hi) * SYNA_TCM_THP_EDGE_GAIN) / 256;

	num = (pos_q8 + 128) * (int)(max + 1);
	den = nodes * 256;
	if (num <= 0)
		return 0;

	return syna_tcm_thp_clamp((num + den / 2) / den, 0, (int)max);
}

static inline void syna_tcm_thp_reset(struct syna_tcm_thp_state *st)
{
	unsigned int i;

	for (i = 0; i < SYNA_TCM_THP_MAX_SLOTS; i++) {
		st->slots[i].state = SYNA_TCM_THP_INACTIVE;
		st->slots[i].raw_x = 0;
		st->slots[i].raw_y = 0;
		st->slots[i].out_x = 0;
		st->slots[i].out_y = 0;
		st->slots[i].anchor_x = 0;
		st->slots[i].anchor_y = 0;
		st->slots[i].vx_q4 = 0;
		st->slots[i].vy_q4 = 0;
		st->slots[i].peak_max = 0;
		st->slots[i].mass_max = 0;
		st->slots[i].prev_mass = 0;
	}
}

static inline void syna_tcm_thp_push_cand(struct syna_tcm_thp_cand *cands,
					  unsigned int *count,
					  unsigned int max_cands,
					  const struct syna_tcm_thp_cand *cand)
{
	unsigned int i, worst;

	if (*count < max_cands) {
		cands[(*count)++] = *cand;
		return;
	}

	worst = 0;
	for (i = 1; i < max_cands; i++) {
		if (cands[i].peak < cands[worst].peak)
			worst = i;
	}
	if (cand->peak > cands[worst].peak)
		cands[worst] = *cand;
}

static inline int syna_tcm_thp_peaks_connected(const unsigned char *nodes,
					       int rows, int cols,
					       struct syna_tcm_thp_scratch *sc,
					       unsigned short cid,
					       int start_r, int start_c,
					       int thresh,
					       const int *acc_r,
					       const int *acc_c,
					       int n_acc)
{
	unsigned int n_nodes = (unsigned int)(rows * cols);
	unsigned int head = 0, tail = 0, i;
	unsigned short gen;
	int start_idx = start_r * cols + start_c;

	sc->vis_gen++;
	if (!sc->vis_gen) {
		for (i = 0; i < n_nodes; i++)
			sc->vis[i] = 0;
		sc->vis_gen = 1;
	}
	gen = sc->vis_gen;

	sc->vis[start_idx] = gen;
	sc->queue[tail++] = (unsigned short)start_idx;

	while (head < tail) {
		int idx = sc->queue[head++];
		int cr = idx / cols;
		int cc = idx % cols;
		int dr, dc;

		for (dr = -1; dr <= 1; dr++) {
			for (dc = -1; dc <= 1; dc++) {
				int nr = cr + dr;
				int nc = cc + dc;
				int nidx, a;

				if (!dr && !dc)
					continue;
				if (nr < 0 || nr >= rows || nc < 0 || nc >= cols)
					continue;

				nidx = nr * cols + nc;
				if (sc->vis[nidx] == gen || sc->comp[nidx] != cid)
					continue;
				if (syna_tcm_thp_node(nodes, rows, cols, nr, nc) < thresh)
					continue;

				for (a = 0; a < n_acc; a++) {
					if (nr == acc_r[a] && nc == acc_c[a])
						return 1;
				}

				sc->vis[nidx] = gen;
				sc->queue[tail++] = (unsigned short)nidx;
			}
		}
	}

	return 0;
}

/*
 * Segments active mutual-capacitance blobs, merges flat-plateau sub-peaks via
 * valley prominence, and computes edge-compensated centroids.
 */
static inline unsigned int
syna_tcm_thp_extract(const unsigned char *nodes, int rows, int cols,
		     unsigned int max_x, unsigned int max_y,
		     struct syna_tcm_thp_scratch *sc,
		     struct syna_tcm_thp_cand *cands, unsigned int max_cands)
{
	unsigned int n_nodes = (unsigned int)(rows * cols);
	unsigned int count = 0, i;
	unsigned short cid = 0;
	int r, c;

	if (!max_cands || sc->cap < n_nodes)
		return 0;

	for (i = 0; i < n_nodes; i++)
		sc->comp[i] = 0;

	for (r = 0; r < rows; r++) {
		for (c = 0; c < cols; c++) {
			int idx = r * cols + c;
			unsigned int head = 0, tail = 0, n_cells = 0;
			int pk_v[SYNA_TCM_THP_MAX_BLOB_PEAKS];
			int pk_r[SYNA_TCM_THP_MAX_BLOB_PEAKS];
			int pk_c[SYNA_TCM_THP_MAX_BLOB_PEAKS];
			int acc_v[SYNA_TCM_THP_MAX_SLOTS];
			int acc_r[SYNA_TCM_THP_MAX_SLOTS];
			int acc_c[SYNA_TCM_THP_MAX_SLOTS];
			int n_peaks = 0, n_acc = 0, p, k;

			if (sc->comp[idx] ||
			    syna_tcm_thp_node(nodes, rows, cols, r, c) <=
			    SYNA_TCM_THP_NOISE_LEVEL)
				continue;

			cid++;
			sc->comp[idx] = cid;
			sc->queue[tail++] = (unsigned short)idx;

			/* 4-connected blob flood-fill above noise floor. */
			while (head < tail) {
				static const int d4[4][2] = {
					{ -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 }
				};
				int cur = sc->queue[head++];
				int cr = cur / cols;
				int cc = cur % cols;
				int d;

				sc->cells[n_cells++] = (unsigned short)cur;
				for (d = 0; d < 4; d++) {
					int nr = cr + d4[d][0];
					int nc = cc + d4[d][1];
					int nidx;

					if (nr < 0 || nr >= rows ||
					    nc < 0 || nc >= cols)
						continue;
					nidx = nr * cols + nc;
					if (sc->comp[nidx])
						continue;
					if (syna_tcm_thp_node(nodes, rows, cols,
							      nr, nc) <=
					    SYNA_TCM_THP_NOISE_LEVEL)
						continue;
					sc->comp[nidx] = cid;
					sc->queue[tail++] = (unsigned short)nidx;
				}
			}

			/* Find 3x3 local maxima >= up threshold inside blob. */
			for (i = 0; i < n_cells; i++) {
				int cidx = sc->cells[i];
				int cr = cidx / cols;
				int cc = cidx % cols;
				int val = syna_tcm_thp_node(nodes, rows, cols,
							    cr, cc);
				int min_pk = syna_tcm_thp_is_edge(cr, cc, rows, cols) ?
					     SYNA_TCM_THP_EDGE_UP_LEVEL :
					     SYNA_TCM_THP_UP_LEVEL;
				int dr, dc, is_pk = 1;

				if (val < min_pk)
					continue;

				for (dr = -1; is_pk && dr <= 1; dr++) {
					for (dc = -1; dc <= 1; dc++) {
						int nv = syna_tcm_thp_node(nodes,
									   rows, cols,
									   cr + dr,
									   cc + dc);

						if (nv > val ||
						    (nv == val &&
						     (dr < 0 || (!dr && dc < 0)))) {
							is_pk = 0;
							break;
						}
					}
				}
				if (!is_pk)
					continue;

				if (n_peaks < SYNA_TCM_THP_MAX_BLOB_PEAKS) {
					pk_v[n_peaks] = val;
					pk_r[n_peaks] = cr;
					pk_c[n_peaks] = cc;
					n_peaks++;
				} else {
					int worst = 0;

					for (p = 1; p < n_peaks; p++) {
						if (pk_v[p] < pk_v[worst])
							worst = p;
					}
					if (val > pk_v[worst]) {
						pk_v[worst] = val;
						pk_r[worst] = cr;
						pk_c[worst] = cc;
					}
				}
			}

			if (!n_peaks)
				continue;

			/* Sort peaks descending by value. */
			for (p = 1; p < n_peaks; p++) {
				int tv = pk_v[p], tr = pk_r[p], tc = pk_c[p];
				int j = p - 1;

				while (j >= 0 && pk_v[j] < tv) {
					pk_v[j + 1] = pk_v[j];
					pk_r[j + 1] = pk_r[j];
					pk_c[j + 1] = pk_c[j];
					j--;
				}
				pk_v[j + 1] = tv;
				pk_r[j + 1] = tr;
				pk_c[j + 1] = tc;
			}

			/* Merge sub-peaks without a real valley between them. */
			for (p = 0; p < n_peaks; p++) {
				int thresh;

				if (!n_acc) {
					acc_v[0] = pk_v[p];
					acc_r[0] = pk_r[p];
					acc_c[0] = pk_c[p];
					n_acc = 1;
					continue;
				}
				if (n_acc >= (int)max_cands ||
				    n_acc >= SYNA_TCM_THP_MAX_SLOTS)
					break;

				thresh = (pk_v[p] * SYNA_TCM_THP_SADDLE_PCT) / 100;
				if (!syna_tcm_thp_peaks_connected(nodes, rows, cols,
								  sc, cid,
								  pk_r[p], pk_c[p],
								  thresh,
								  acc_r, acc_c,
								  n_acc)) {
					acc_v[n_acc] = pk_v[p];
					acc_r[n_acc] = pk_r[p];
					acc_c[n_acc] = pk_c[p];
					n_acc++;
				}
			}

			if (n_acc == 1) {
				int pr = acc_r[0], pc = acc_c[0];
				int sum = 0, sum_dr = 0, sum_dc = 0;

				for (i = 0; i < n_cells; i++) {
					int cidx = sc->cells[i];
					int cr = cidx / cols;
					int cc = cidx % cols;
					int dr = cr - pr;
					int dc = cc - pc;
					int w;

					if (dr < -SYNA_TCM_THP_BLOB_REACH ||
					    dr > SYNA_TCM_THP_BLOB_REACH ||
					    dc < -SYNA_TCM_THP_BLOB_REACH ||
					    dc > SYNA_TCM_THP_BLOB_REACH)
						continue;

					w = syna_tcm_thp_node(nodes, rows, cols,
							      cr, cc) -
					    SYNA_TCM_THP_NOISE_LEVEL;
					if (w > 0) {
						sum += w;
						sum_dr += w * dr;
						sum_dc += w * dc;
					}
				}
				if (sum > 0) {
					struct syna_tcm_thp_cand cand;
					int rq8 = pr * 256 +
						  syna_tcm_thp_div_round(sum_dr * 256, sum);
					int cq8 = pc * 256 +
						  syna_tcm_thp_div_round(sum_dc * 256, sum);

					cand.x = syna_tcm_thp_scale(rq8, rows, max_x);
					cand.y = syna_tcm_thp_scale(cq8, cols, max_y);
					cand.peak = acc_v[0];
					cand.mass = sum;
					cand.edge = (unsigned char)
						    syna_tcm_thp_is_edge(pr, pc, rows, cols);
					syna_tcm_thp_push_cand(cands, &count,
							       max_cands, &cand);
				}
			} else {
				/* Partition multi-finger blob by nearest peak, splitting ties. */
				int sum[SYNA_TCM_THP_MAX_SLOTS];
				int sum_dr[SYNA_TCM_THP_MAX_SLOTS];
				int sum_dc[SYNA_TCM_THP_MAX_SLOTS];

				for (k = 0; k < n_acc; k++) {
					sum[k] = 0;
					sum_dr[k] = 0;
					sum_dc[k] = 0;
				}

				for (i = 0; i < n_cells; i++) {
					int cidx = sc->cells[i];
					int cr = cidx / cols;
					int cc = cidx % cols;
					int best_d2 = 0x7fffffff, ties = 0, w;

					for (k = 0; k < n_acc; k++) {
						int dr = cr - acc_r[k];
						int dc = cc - acc_c[k];
						int d2 = dr * dr + dc * dc;

						if (d2 < best_d2) {
							best_d2 = d2;
							ties = 1;
						} else if (d2 == best_d2) {
							ties++;
						}
					}

					if (best_d2 > SYNA_TCM_THP_SPLIT_REACH *
						      SYNA_TCM_THP_SPLIT_REACH ||
					    !ties)
						continue;

					w = (syna_tcm_thp_node(nodes, rows, cols,
							       cr, cc) -
					     SYNA_TCM_THP_NOISE_LEVEL) / ties;
					if (w <= 0)
						continue;

					for (k = 0; k < n_acc; k++) {
						int dr = cr - acc_r[k];
						int dc = cc - acc_c[k];

						if (dr * dr + dc * dc == best_d2) {
							sum[k] += w;
							sum_dr[k] += w * dr;
							sum_dc[k] += w * dc;
						}
					}
				}

				for (k = 0; k < n_acc; k++) {
					struct syna_tcm_thp_cand cand;
					int rq8, cq8;

					if (sum[k] <= 0)
						continue;
					rq8 = acc_r[k] * 256 +
					      syna_tcm_thp_div_round(sum_dr[k] * 256, sum[k]);
					cq8 = acc_c[k] * 256 +
					      syna_tcm_thp_div_round(sum_dc[k] * 256, sum[k]);
					cand.x = syna_tcm_thp_scale(rq8, rows, max_x);
					cand.y = syna_tcm_thp_scale(cq8, cols, max_y);
					cand.peak = acc_v[k];
					cand.mass = sum[k];
					cand.edge = (unsigned char)
						    syna_tcm_thp_is_edge(acc_r[k], acc_c[k],
									 rows, cols);
					syna_tcm_thp_push_cand(cands, &count,
							       max_cands, &cand);
				}
			}
		}
	}

	return count;
}

/*
 * Matches extracted candidates to tracked slots, applies 1-frame landing
 * confirmation, stationary jitter lock, lift-off peel stabilization, and
 * speed-adaptive filtering. Returns the number of slots currently active
 * (LOCKED or MOVING) to report to the input subsystem.
 */
static inline unsigned int
syna_tcm_thp_process(struct syna_tcm_thp_state *st,
		     const unsigned char *nodes, int rows, int cols,
		     unsigned int max_x, unsigned int max_y, int dt_ms,
		     struct syna_tcm_thp_scratch *sc, int *any_tracked_out)
{
	unsigned int max_slots = st->max_slots;
	unsigned int n_cands, si, ci, reported = 0;
	int matched[SYNA_TCM_THP_MAX_SLOTS];
	unsigned char used_cand[SYNA_TCM_THP_MAX_SLOTS];
	unsigned int freed_mask = 0;
	int lock_dist, up_lock_dist, still_gate, move_gate;
	int any_tracked = 0;

	if (max_slots > SYNA_TCM_THP_MAX_SLOTS)
		max_slots = SYNA_TCM_THP_MAX_SLOTS;

	dt_ms = syna_tcm_thp_clamp(dt_ms, 1, 100);
	lock_dist = (int)((max_x * 15u + 500u) / 1000u);
	if (lock_dist < 12)
		lock_dist = 12;
	up_lock_dist = (int)((max_x * 27u + 500u) / 1000u);
	if (up_lock_dist < 20)
		up_lock_dist = 20;
	still_gate = syna_tcm_thp_clamp((int)(max_x / 14u) + dt_ms * 8, 90, 150);
	move_gate = syna_tcm_thp_clamp((int)(max_x / 12u) + dt_ms * 22, 120,
				       syna_tcm_thp_clamp((int)(max_x / 4u), 160, 320));

	n_cands = syna_tcm_thp_extract(nodes, rows, cols, max_x, max_y, sc,
				       st->cands, max_slots);

	for (si = 0; si < max_slots; si++)
		matched[si] = -1;
	for (ci = 0; ci < n_cands; ci++)
		used_cand[ci] = 0;

	/* Greedy nearest-neighbor matching against velocity-predicted slots. */
	for (;;) {
		int best_d2 = 0x7fffffff;
		int best_si = -1, best_ci = -1;

		for (si = 0; si < max_slots; si++) {
			const struct syna_tcm_thp_slot *s = &st->slots[si];
			int px, py, gate, gate2;

			if (s->state == SYNA_TCM_THP_INACTIVE || matched[si] >= 0)
				continue;

			if (s->state == SYNA_TCM_THP_MOVING) {
				px = s->raw_x + s->vx_q4 / 16;
				py = s->raw_y + s->vy_q4 / 16;
				gate = move_gate;
			} else {
				px = s->raw_x;
				py = s->raw_y;
				gate = still_gate;
			}
			gate2 = gate * gate;

			for (ci = 0; ci < n_cands; ci++) {
				int dx, dy, d2;

				if (used_cand[ci])
					continue;
				dx = st->cands[ci].x - px;
				dy = st->cands[ci].y - py;
				d2 = dx * dx + dy * dy;
				if (d2 <= gate2 && d2 < best_d2) {
					best_d2 = d2;
					best_si = (int)si;
					best_ci = (int)ci;
				}
			}
		}

		if (best_si < 0)
			break;
		matched[best_si] = best_ci;
		used_cand[best_ci] = 1;
	}

	/* Update matched slots and drop unmatched ones. */
	for (si = 0; si < max_slots; si++) {
		struct syna_tcm_thp_slot *s = &st->slots[si];
		const struct syna_tcm_thp_cand *c;

		if (matched[si] < 0) {
			if (s->state >= SYNA_TCM_THP_LOCKED)
				freed_mask |= 1u << si;
			s->state = SYNA_TCM_THP_INACTIVE;
			continue;
		}

		c = &st->cands[matched[si]];
		if (s->state == SYNA_TCM_THP_PENDING) {
			/* Second consecutive frame confirms touch-down at settled centroid. */
			s->state = SYNA_TCM_THP_LOCKED;
			s->raw_x = c->x;
			s->raw_y = c->y;
			s->out_x = c->x;
			s->out_y = c->y;
			s->anchor_x = c->x;
			s->anchor_y = c->y;
			s->vx_q4 = 0;
			s->vy_q4 = 0;
			if (c->peak > s->peak_max)
				s->peak_max = c->peak;
			if (c->mass > s->mass_max)
				s->mass_max = c->mass;
			s->prev_mass = c->mass;
		} else {
			int dx = c->x - s->raw_x;
			int dy = c->y - s->raw_y;
			int peeling;

			s->vx_q4 = (s->vx_q4 + dx * 16) / 2;
			s->vy_q4 = (s->vy_q4 + dy * 16) / 2;
			s->raw_x = c->x;
			s->raw_y = c->y;
			if (c->peak > s->peak_max)
				s->peak_max = c->peak;
			if (c->mass > s->mass_max)
				s->mass_max = c->mass;

			peeling = ((long long)c->mass * 100 <
				   (long long)s->mass_max * 65 &&
				   (long long)c->mass * 100 <
				   (long long)s->prev_mass * 90) ||
				  (c->peak * 100 < s->peak_max * 65 &&
				   c->mass < s->prev_mass);

			if (s->state == SYNA_TCM_THP_LOCKED) {
				int adx = c->x - s->anchor_x;
				int ady = c->y - s->anchor_y;
				int lim = peeling ? up_lock_dist : lock_dist;

				if (adx * adx + ady * ady >= lim * lim) {
					int spd2 = s->vx_q4 * s->vx_q4 +
						   s->vy_q4 * s->vy_q4;

					s->state = SYNA_TCM_THP_MOVING;
					if (spd2 >= (8 * 16) * (8 * 16)) {
						s->out_x = c->x;
						s->out_y = c->y;
					} else {
						s->out_x = (s->out_x + c->x + 1) / 2;
						s->out_y = (s->out_y + c->y + 1) / 2;
					}
				}
			} else {
				int spd2 = s->vx_q4 * s->vx_q4 +
					   s->vy_q4 * s->vy_q4;
				int dot = dx * s->vx_q4 + dy * s->vy_q4;
				int step2 = dx * dx + dy * dy;

				/*
				 * Freeze peeling lift-off jitter when stationary
				 * or reversing abruptly, while preserving full
				 * release velocity for real swipes and flings.
				 */
				if (!(peeling &&
				      (spd2 < (3 * 16) * (3 * 16) ||
				       (dot < 0 && step2 > 16)))) {
					if (spd2 >= (12 * 16) * (12 * 16)) {
						s->out_x = c->x;
						s->out_y = c->y;
					} else if (spd2 >= (4 * 16) * (4 * 16)) {
						s->out_x = (3 * c->x + s->out_x + 2) / 4;
						s->out_y = (3 * c->y + s->out_y + 2) / 4;
					} else {
						int odx = c->x - s->out_x;
						int ody = c->y - s->out_y;

						if (odx * odx + ody * ody >=
						    SYNA_TCM_THP_MOVE_DEADZONE *
						    SYNA_TCM_THP_MOVE_DEADZONE) {
							s->out_x = (c->x + s->out_x + 1) / 2;
							s->out_y = (c->y + s->out_y + 1) / 2;
						}
					}
				}

				/* Gently adapt reference peaks during steady drags. */
				if (c->mass < s->mass_max)
					s->mass_max -= (s->mass_max - c->mass) / 32;
				if (c->peak < s->peak_max)
					s->peak_max -= (s->peak_max - c->peak) / 32;
			}
			s->prev_mass = c->mass;
		}
	}

	/* Start unmatched strong candidates in PENDING (1-frame settle). */
	for (ci = 0; ci < n_cands; ci++) {
		const struct syna_tcm_thp_cand *c = &st->cands[ci];
		int down_thd;
		int free_si = -1;

		if (used_cand[ci])
			continue;

		down_thd = c->edge ? SYNA_TCM_THP_EDGE_DOWN_LEVEL :
				     SYNA_TCM_THP_DOWN_LEVEL;
		if (c->peak < down_thd || c->mass < SYNA_TCM_THP_MIN_MASS)
			continue;

		/* Prefer slots not lifted on this exact frame. */
		for (si = 0; si < max_slots; si++) {
			if (st->slots[si].state == SYNA_TCM_THP_INACTIVE &&
			    !(freed_mask & (1u << si))) {
				free_si = (int)si;
				break;
			}
		}
		if (free_si < 0) {
			for (si = 0; si < max_slots; si++) {
				if (st->slots[si].state == SYNA_TCM_THP_INACTIVE) {
					free_si = (int)si;
					break;
				}
			}
		}
		if (free_si < 0)
			break;

		st->slots[free_si].state = SYNA_TCM_THP_PENDING;
		st->slots[free_si].raw_x = c->x;
		st->slots[free_si].raw_y = c->y;
		st->slots[free_si].out_x = c->x;
		st->slots[free_si].out_y = c->y;
		st->slots[free_si].anchor_x = c->x;
		st->slots[free_si].anchor_y = c->y;
		st->slots[free_si].vx_q4 = 0;
		st->slots[free_si].vy_q4 = 0;
		st->slots[free_si].peak_max = c->peak;
		st->slots[free_si].mass_max = c->mass;
		st->slots[free_si].prev_mass = c->mass;
	}

	for (si = 0; si < max_slots; si++) {
		if (st->slots[si].state != SYNA_TCM_THP_INACTIVE)
			any_tracked = 1;
		if (st->slots[si].state >= SYNA_TCM_THP_LOCKED)
			reported++;
	}

	if (any_tracked_out)
		*any_tracked_out = any_tracked;

	return reported;
}

#endif
