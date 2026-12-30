/*
 * Portable ext2 on-disk engine (4 KiB blocks, rev 1, 256 B inodes, indirect blocks,
 * standard directories, and EXT2_XATTR_INDEX_USER extended attribute blocks).
 * Uses preallocated 4 KiB scratch buffers (no Z_WAITOK kalloc under em_lock during pageout).
 * Compiles identically inside XNU kernel and in the Linux host test harness.
 */

#ifdef EXT2_HOST_TEST
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#define ext2_kalloc(sz)       calloc(1, (sz))
#define ext2_kfree(ptr, sz)   ((void)(sz), free(ptr))
#ifndef ENOATTR
#define ENOATTR ENODATA
#endif
#else
#include <kern/kalloc.h>
#include <libkern/libkern.h>
#include <sys/errno.h>
#include <sys/systm.h>
#define ext2_kalloc(sz)       kalloc_data((sz), Z_WAITOK | Z_ZERO)
#define ext2_kfree(ptr, sz)   kfree_data((ptr), (sz))
#endif

#include "ext2_core.h"

#define EXT2_BLK_SZ           4096u
#define EXT2_DIR_REC_LEN(nl)  (((uint16_t)(8u + (nl) + 3u)) & ~3u)

/*
 * Scratch buffer slot assignments (all serialized under caller's em_lock):
 *   scratch[0]: bitmap / superblock / inode table I/O (leaf ops)
 *   scratch[1]: zero block (always zeroed) or xattr oldblk
 *   scratch[2]: dir / bmap indirect block / xattr newblk
 *   scratch[3]: free_branch depth 1
 *   scratch[4]: free_branch depth 2 / 3 (depth 3 uses local-free recursion via scratch[2..4])
 */
#define S_LEAF   0u
#define S_AUX    1u
#define S_WORK   2u
#define S_BR1    3u
#define S_BR2    4u

static inline uint32_t
ext2_now(struct ext2_fs *fs)
{
	return fs->bio.now_sec ? fs->bio.now_sec(fs->bio_ctx) : 0;
}

static void
ext2_mark_dirty(struct ext2_fs *fs)
{
	if (!fs->rdonly && (fs->sb.s_state & EXT2_VALID_FS) != 0) {
		fs->sb.s_state &= (uint16_t)~EXT2_VALID_FS;
		fs->sb_dirty = true;
	}
}

static void
ext2_free_scratch(struct ext2_fs *fs)
{
	for (uint32_t i = 0; i < EXT2_SCRATCH_COUNT; i++) {
		if (fs->scratch[i] != NULL) {
			ext2_kfree(fs->scratch[i], EXT2_BLK_SZ);
			fs->scratch[i] = NULL;
		}
	}
}

static int
ext2_flush_sb(struct ext2_fs *fs)
{
	uint8_t *blk = fs->scratch[S_LEAF];
	int err;

	if (fs->rdonly || !fs->sb_dirty) {
		return 0;
	}
	err = fs->bio.read_blk(fs->bio_ctx, 0, blk);
	if (err == 0) {
		fs->sb.s_wtime = ext2_now(fs);
		memcpy(blk + EXT2_SUPER_OFFSET, &fs->sb, sizeof(fs->sb));
		err = fs->bio.write_blk(fs->bio_ctx, 0, blk, true);
		if (err == 0) {
			fs->sb_dirty = false;
		}
	}
	return err;
}

static int
ext2_flush_gdt(struct ext2_fs *fs)
{
	uint8_t *blk = fs->scratch[S_LEAF];
	uint32_t gdt_first = fs->sb.s_first_data_block + 1u;
	uint32_t total_bytes = fs->ngroups * (uint32_t)sizeof(struct ext2_group_desc);
	int err = 0;

	if (fs->rdonly || !fs->gdt_dirty) {
		return 0;
	}
	for (uint32_t i = 0; i < fs->gdt_blocks && err == 0; i++) {
		uint32_t off = i * EXT2_BLK_SZ;
		uint32_t take = total_bytes - off;
		if (take > EXT2_BLK_SZ) {
			take = EXT2_BLK_SZ;
		}
		memset(blk, 0, EXT2_BLK_SZ);
		memcpy(blk, (const uint8_t *)fs->groups + off, take);
		err = fs->bio.write_blk(fs->bio_ctx, gdt_first + i, blk, true);
	}
	if (err == 0) {
		fs->gdt_dirty = false;
	}
	return err;
}

int
ext2_fs_open(struct ext2_fs *fs, const struct ext2_bio *bio, void *ctx, bool rdonly, bool *was_dirty)
{
	uint32_t gdt_first, total_bytes;
	uint64_t ng64;
	int err;

	memset(fs, 0, sizeof(*fs));
	fs->bio = *bio;
	fs->bio_ctx = ctx;
	fs->rdonly = rdonly;

	for (uint32_t i = 0; i < EXT2_SCRATCH_COUNT; i++) {
		fs->scratch[i] = ext2_kalloc(EXT2_BLK_SZ);
		if (fs->scratch[i] == NULL) {
			ext2_free_scratch(fs);
			return ENOMEM;
		}
	}

	err = fs->bio.read_blk(fs->bio_ctx, 0, fs->scratch[S_LEAF]);
	if (err != 0) {
		ext2_free_scratch(fs);
		return err;
	}
	memcpy(&fs->sb, fs->scratch[S_LEAF] + EXT2_SUPER_OFFSET, sizeof(fs->sb));

	if (fs->sb.s_magic != EXT2_SUPER_MAGIC || fs->sb.s_log_block_size != 2u ||
	    fs->sb.s_first_data_block != 0u) {
		ext2_free_scratch(fs);
		return EINVAL;
	}
	if ((fs->sb.s_feature_incompat & ~EXT2_FEATURE_INCOMPAT_FILETYPE) != 0) {
		ext2_free_scratch(fs);
		return ENOTSUP;
	}
	if (!rdonly &&
	    (fs->sb.s_feature_ro_compat & ~(EXT2_FEATURE_RO_COMPAT_SPARSE_SUPER | EXT2_FEATURE_RO_COMPAT_LARGE_FILE)) != 0) {
		ext2_free_scratch(fs);
		return ENOTSUP;
	}

	fs->block_size = 1024u << fs->sb.s_log_block_size;
	fs->ptrs_per_blk = fs->block_size / 4u;
	fs->sectors_per_blk = fs->block_size / 512u;
	fs->inode_size = (fs->sb.s_rev_level >= 1u && fs->sb.s_inode_size >= EXT2_GOOD_OLD_INODE_SIZE)
	    ? fs->sb.s_inode_size : EXT2_GOOD_OLD_INODE_SIZE;
	if (fs->inode_size > sizeof(struct ext2_inode) || (fs->block_size % fs->inode_size) != 0) {
		ext2_free_scratch(fs);
		return EINVAL;
	}
	fs->inodes_per_blk = fs->block_size / fs->inode_size;
	if (fs->sb.s_blocks_per_group == 0 || fs->sb.s_inodes_per_group == 0 ||
	    fs->sb.s_blocks_count <= fs->sb.s_first_data_block) {
		ext2_free_scratch(fs);
		return EINVAL;
	}

	ng64 = ((uint64_t)(fs->sb.s_blocks_count - fs->sb.s_first_data_block) +
	    (uint64_t)fs->sb.s_blocks_per_group - 1ULL) / (uint64_t)fs->sb.s_blocks_per_group;
	if (ng64 == 0 || ng64 > 65536ULL) {
		ext2_free_scratch(fs);
		return EINVAL;
	}
	fs->ngroups = (uint32_t)ng64;
	total_bytes = fs->ngroups * (uint32_t)sizeof(struct ext2_group_desc);
	fs->gdt_blocks = (total_bytes + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ;
	fs->groups = ext2_kalloc(fs->gdt_blocks * EXT2_BLK_SZ);
	if (fs->groups == NULL) {
		ext2_free_scratch(fs);
		return ENOMEM;
	}

	gdt_first = fs->sb.s_first_data_block + 1u;
	for (uint32_t i = 0; i < fs->gdt_blocks; i++) {
		err = fs->bio.read_blk(fs->bio_ctx, gdt_first + i, (uint8_t *)fs->groups + i * EXT2_BLK_SZ);
		if (err != 0) {
			ext2_kfree(fs->groups, fs->gdt_blocks * EXT2_BLK_SZ);
			fs->groups = NULL;
			ext2_free_scratch(fs);
			return err;
		}
	}

	if (was_dirty != NULL) {
		*was_dirty = (fs->sb.s_state & EXT2_VALID_FS) == 0;
	}
	if (!rdonly) {
		fs->sb.s_state &= (uint16_t)~EXT2_VALID_FS;
		fs->sb.s_mnt_count++;
		fs->sb.s_mtime = ext2_now(fs);
		fs->sb_dirty = true;
		err = ext2_flush_sb(fs);
		if (err != 0) {
			ext2_kfree(fs->groups, fs->gdt_blocks * EXT2_BLK_SZ);
			fs->groups = NULL;
			ext2_free_scratch(fs);
			return err;
		}
	}
	return 0;
}

int
ext2_fs_sync(struct ext2_fs *fs)
{
	int err = ext2_flush_gdt(fs);
	if (err == 0) {
		err = ext2_flush_sb(fs);
	}
	if (err == 0 && fs->bio.sync_dev != NULL) {
		err = fs->bio.sync_dev(fs->bio_ctx);
	}
	return err;
}

int
ext2_fs_close(struct ext2_fs *fs)
{
	int err = 0;

	if (!fs->rdonly) {
		fs->sb.s_state |= EXT2_VALID_FS;
		fs->sb_dirty = true;
		err = ext2_fs_sync(fs);
	}
	if (fs->groups != NULL) {
		ext2_kfree(fs->groups, fs->gdt_blocks * EXT2_BLK_SZ);
		fs->groups = NULL;
	}
	ext2_free_scratch(fs);
	return err;
}

/* ---- Inode table read / write ---- */

static int
ext2_inode_loc(struct ext2_fs *fs, uint32_t ino, uint32_t *blk_out, uint32_t *off_out)
{
	uint32_t grp, idx, blk_off;

	if (ino < 1u || ino > fs->sb.s_inodes_count) {
		return EINVAL;
	}
	grp = (ino - 1u) / fs->sb.s_inodes_per_group;
	idx = (ino - 1u) % fs->sb.s_inodes_per_group;
	if (grp >= fs->ngroups) {
		return EINVAL;
	}
	blk_off = idx / fs->inodes_per_blk;
	*blk_out = fs->groups[grp].bg_inode_table + blk_off;
	*off_out = (idx % fs->inodes_per_blk) * fs->inode_size;
	return 0;
}

int
ext2_inode_read(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *out)
{
	uint32_t blk, off;
	uint8_t *buf = fs->scratch[S_LEAF];
	int err;

	err = ext2_inode_loc(fs, ino, &blk, &off);
	if (err != 0) {
		return err;
	}
	err = fs->bio.read_blk(fs->bio_ctx, blk, buf);
	if (err == 0) {
		memset(out, 0, sizeof(*out));
		memcpy(out, buf + off, fs->inode_size);
	}
	return err;
}

int
ext2_inode_write(struct ext2_fs *fs, uint32_t ino, const struct ext2_inode *in)
{
	uint32_t blk, off;
	uint8_t *buf = fs->scratch[S_LEAF];
	int err;

	if (fs->rdonly) {
		return EROFS;
	}
	ext2_mark_dirty(fs);
	err = ext2_inode_loc(fs, ino, &blk, &off);
	if (err != 0) {
		return err;
	}
	err = fs->bio.read_blk(fs->bio_ctx, blk, buf);
	if (err == 0) {
		memcpy(buf + off, in, fs->inode_size);
		err = fs->bio.write_blk(fs->bio_ctx, blk, buf, true);
	}
	return err;
}

/* ---- Block & inode bitmap allocators ---- */

static uint32_t
ext2_group_blocks(const struct ext2_fs *fs, uint32_t grp)
{
	uint32_t start = fs->sb.s_first_data_block + grp * fs->sb.s_blocks_per_group;
	uint32_t rem = fs->sb.s_blocks_count - start;
	return rem < fs->sb.s_blocks_per_group ? rem : fs->sb.s_blocks_per_group;
}

int
ext2_block_alloc_ex(struct ext2_fs *fs, uint32_t goal_group, bool zero_init,
    uint32_t max_count, uint32_t *blk_out, uint32_t *got_count)
{
	uint8_t *bmap = fs->scratch[S_LEAF];
	uint8_t *zero = fs->scratch[S_AUX];
	int err = ENOSPC;

	if (fs->rdonly) {
		return EROFS;
	}
	if (fs->sb.s_free_blocks_count == 0) {
		return ENOSPC;
	}
	if (max_count == 0) {
		max_count = 1u;
	}
	if (zero_init) {
		memset(zero, 0, EXT2_BLK_SZ);
	}
	ext2_mark_dirty(fs);

	for (uint32_t pass = 0; pass < fs->ngroups; pass++) {
		uint32_t grp = (goal_group + pass) % fs->ngroups;
		uint32_t nblks;

		if (fs->groups[grp].bg_free_blocks_count == 0) {
			continue;
		}
		err = fs->bio.read_blk(fs->bio_ctx, fs->groups[grp].bg_block_bitmap, bmap);
		if (err != 0) {
			break;
		}
		nblks = ext2_group_blocks(fs, grp);
		for (uint32_t bit = 0; bit < nblks; bit++) {
			if ((bmap[bit >> 3] & (1u << (bit & 7u))) == 0) {
				uint32_t pblk = fs->sb.s_first_data_block + grp * fs->sb.s_blocks_per_group + bit;
				uint32_t run = 1u;
				uint32_t cap = max_count;

				if (cap > fs->groups[grp].bg_free_blocks_count) {
					cap = fs->groups[grp].bg_free_blocks_count;
				}
				while (run < cap && (bit + run) < nblks &&
				    (bmap[(bit + run) >> 3] & (1u << ((bit + run) & 7u))) == 0) {
					run++;
				}
				for (uint32_t k = 0; k < run; k++) {
					uint32_t b = bit + k;
					bmap[b >> 3] |= (uint8_t)(1u << (b & 7u));
					if (zero_init) {
						err = fs->bio.write_blk(fs->bio_ctx, pblk + k, zero, false);
						if (err != 0) {
							return err;
						}
					}
				}
				err = fs->bio.write_blk(fs->bio_ctx, fs->groups[grp].bg_block_bitmap, bmap, true);
				if (err == 0) {
					fs->groups[grp].bg_free_blocks_count = (uint16_t)(fs->groups[grp].bg_free_blocks_count - run);
					fs->sb.s_free_blocks_count -= run;
					fs->gdt_dirty = true;
					fs->sb_dirty = true;
					*blk_out = pblk;
					if (got_count != NULL) {
						*got_count = run;
					}
				}
				return err;
			}
		}
		err = ENOSPC;
	}
	return err;
}

int
ext2_block_alloc(struct ext2_fs *fs, uint32_t goal_group, uint32_t *blk_out)
{
	return ext2_block_alloc_ex(fs, goal_group, true, 1u, blk_out, NULL);
}

int
ext2_block_free(struct ext2_fs *fs, uint32_t blk)
{
	uint32_t rel, grp, bit;
	uint8_t *bmap = fs->scratch[S_LEAF];
	int err;

	if (fs->rdonly) {
		return EROFS;
	}
	if (blk < fs->sb.s_first_data_block || blk >= fs->sb.s_blocks_count) {
		return EINVAL;
	}
	ext2_mark_dirty(fs);
	rel = blk - fs->sb.s_first_data_block;
	grp = rel / fs->sb.s_blocks_per_group;
	bit = rel % fs->sb.s_blocks_per_group;
	if (grp >= fs->ngroups) {
		return EINVAL;
	}

	err = fs->bio.read_blk(fs->bio_ctx, fs->groups[grp].bg_block_bitmap, bmap);
	if (err == 0 && (bmap[bit >> 3] & (1u << (bit & 7u))) != 0) {
		bmap[bit >> 3] &= (uint8_t)~(1u << (bit & 7u));
		err = fs->bio.write_blk(fs->bio_ctx, fs->groups[grp].bg_block_bitmap, bmap, true);
		if (err == 0) {
			fs->groups[grp].bg_free_blocks_count++;
			fs->sb.s_free_blocks_count++;
			fs->gdt_dirty = true;
			fs->sb_dirty = true;
		}
	}
	return err;
}

int
ext2_inode_alloc(struct ext2_fs *fs, uint32_t parent_ino, bool is_dir, uint32_t *ino_out)
{
	uint32_t goal_grp = (parent_ino >= 1u) ? ((parent_ino - 1u) / fs->sb.s_inodes_per_group) : 0;
	uint32_t first_ino = (fs->sb.s_rev_level >= 1u && fs->sb.s_first_ino > 0)
	    ? fs->sb.s_first_ino : EXT2_GOOD_OLD_FIRST_INO;
	uint8_t *imap = fs->scratch[S_LEAF];
	int err = ENOSPC;

	if (fs->rdonly) {
		return EROFS;
	}
	if (fs->sb.s_free_inodes_count == 0) {
		return ENOSPC;
	}
	ext2_mark_dirty(fs);
	for (uint32_t pass = 0; pass < fs->ngroups; pass++) {
		uint32_t grp = (goal_grp + pass) % fs->ngroups;
		uint32_t start_bit = (grp == 0 && first_ino > 1u) ? (first_ino - 1u) : 0u;

		if (fs->groups[grp].bg_free_inodes_count == 0) {
			continue;
		}
		err = fs->bio.read_blk(fs->bio_ctx, fs->groups[grp].bg_inode_bitmap, imap);
		if (err != 0) {
			break;
		}
		for (uint32_t bit = start_bit; bit < fs->sb.s_inodes_per_group; bit++) {
			if ((imap[bit >> 3] & (1u << (bit & 7u))) == 0) {
				uint32_t ino = grp * fs->sb.s_inodes_per_group + bit + 1u;

				imap[bit >> 3] |= (uint8_t)(1u << (bit & 7u));
				err = fs->bio.write_blk(fs->bio_ctx, fs->groups[grp].bg_inode_bitmap, imap, true);
				if (err == 0) {
					fs->groups[grp].bg_free_inodes_count--;
					fs->sb.s_free_inodes_count--;
					if (is_dir) {
						fs->groups[grp].bg_used_dirs_count++;
					}
					fs->gdt_dirty = true;
					fs->sb_dirty = true;
					*ino_out = ino;
				}
				return err;
			}
		}
		err = ENOSPC;
	}
	return err;
}

int
ext2_inode_free(struct ext2_fs *fs, uint32_t ino, bool is_dir)
{
	struct ext2_inode in;
	uint32_t grp, bit;
	uint8_t *imap = fs->scratch[S_LEAF];
	int err;

	if (fs->rdonly) {
		return EROFS;
	}
	if (ino < 1u || ino > fs->sb.s_inodes_count) {
		return EINVAL;
	}
	err = ext2_inode_read(fs, ino, &in);
	if (err == 0) {
		uint32_t now = ext2_now(fs);
		in.i_dtime = now ? now : 1u;
		in.i_links_count = 0;
		err = ext2_inode_write(fs, ino, &in);
	}
	if (err != 0) {
		return err;
	}

	grp = (ino - 1u) / fs->sb.s_inodes_per_group;
	bit = (ino - 1u) % fs->sb.s_inodes_per_group;
	err = fs->bio.read_blk(fs->bio_ctx, fs->groups[grp].bg_inode_bitmap, imap);
	if (err == 0 && (imap[bit >> 3] & (1u << (bit & 7u))) != 0) {
		imap[bit >> 3] &= (uint8_t)~(1u << (bit & 7u));
		err = fs->bio.write_blk(fs->bio_ctx, fs->groups[grp].bg_inode_bitmap, imap, true);
		if (err == 0) {
			fs->groups[grp].bg_free_inodes_count++;
			fs->sb.s_free_inodes_count++;
			if (is_dir && fs->groups[grp].bg_used_dirs_count > 0) {
				fs->groups[grp].bg_used_dirs_count--;
			}
			fs->gdt_dirty = true;
			fs->sb_dirty = true;
		}
	}
	return err;
}

/* ---- Block mapping (direct / 1x / 2x / 3x indirect) & truncate ---- */

static int
ext2_indir_step(struct ext2_fs *fs, uint32_t goal_grp, struct ext2_inode *inode,
    uint32_t *slot_ptr, bool alloc, bool *inode_dirty, uint32_t *out_blk)
{
	if (*slot_ptr == 0) {
		if (!alloc) {
			*out_blk = 0;
			return 0;
		}
		uint32_t nb = 0;
		int err = ext2_block_alloc(fs, goal_grp, &nb);
		if (err != 0) {
			return err;
		}
		*slot_ptr = nb;
		inode->i_blocks += fs->sectors_per_blk;
		*inode_dirty = true;
	}
	*out_blk = *slot_ptr;
	return 0;
}

/* Allocate up to want contiguous leaf data blocks into a slice of zeroed pointer slots */
static int
ext2_alloc_leaf_run(struct ext2_fs *fs, uint32_t goal_grp, struct ext2_inode *inode,
    uint32_t *slots, uint32_t max_slots, bool zero_data, bool *inode_dirty,
    uint32_t *pblk_out, uint32_t *run_out)
{
	uint32_t want = 0;
	uint32_t pblk = 0, got = 0;
	int err;

	while (want < max_slots && slots[want] == 0) {
		want++;
	}
	if (want == 0) {
		want = 1u;
	}
	err = ext2_block_alloc_ex(fs, goal_grp, zero_data, want, &pblk, &got);
	if (err != 0) {
		return err;
	}
	for (uint32_t k = 0; k < got; k++) {
		slots[k] = pblk + k;
	}
	inode->i_blocks += got * fs->sectors_per_blk;
	*inode_dirty = true;
	*pblk_out = pblk;
	*run_out = got;
	return 0;
}

int
ext2_bmap_ex(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    uint32_t lblk, uint32_t max_blks, uint32_t flags,
    uint32_t *pblk_out, uint32_t *run_out, bool *inode_dirty_out)
{
	uint32_t P = fs->ptrs_per_blk;
	uint32_t goal_grp = (ino >= 1u) ? ((ino - 1u) / fs->sb.s_inodes_per_group) : 0;
	bool alloc = (flags & EXT2_BMAP_ALLOC) != 0;
	bool zero_data = (flags & EXT2_BMAP_NOZERO_DATA) == 0;
	bool defer_inode = (flags & EXT2_BMAP_DEFER_INODE) != 0;
	uint32_t pblk = 0, run = 1u;
	bool inode_dirty = false;
	int err = 0;

	if (max_blks == 0) {
		max_blks = 1u;
	}

	if (lblk < EXT2_NDIR_BLOCKS) {
		uint32_t avail = EXT2_NDIR_BLOCKS - lblk;
		uint32_t cap = max_blks < avail ? max_blks : avail;

		if (inode->i_block[lblk] == 0 && alloc) {
			err = ext2_alloc_leaf_run(fs, goal_grp, inode, &inode->i_block[lblk], cap,
			    zero_data, &inode_dirty, &pblk, &run);
		} else {
			pblk = inode->i_block[lblk];
			if (pblk != 0) {
				while (run < cap && inode->i_block[lblk + run] == pblk + run) {
					run++;
				}
			}
		}
		goto finish;
	}

	uint32_t rem = lblk - EXT2_NDIR_BLOCKS;
	uint32_t *buf = (uint32_t *)fs->scratch[S_WORK];

	if (rem < P) {
		uint32_t iblk = 0;
		err = ext2_indir_step(fs, goal_grp, inode, &inode->i_block[EXT2_IND_BLOCK], alloc, &inode_dirty, &iblk);
		if (err == 0 && iblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, iblk, buf);
			if (err == 0) {
				uint32_t avail = P - rem;
				uint32_t cap = max_blks < avail ? max_blks : avail;

				if (buf[rem] == 0 && alloc) {
					err = ext2_alloc_leaf_run(fs, goal_grp, inode, &buf[rem], cap,
					    zero_data, &inode_dirty, &pblk, &run);
					if (err == 0) {
						err = fs->bio.write_blk(fs->bio_ctx, iblk, buf, true);
					}
				} else {
					pblk = buf[rem];
					if (pblk != 0) {
						while (run < cap && buf[rem + run] == pblk + run) {
							run++;
						}
					}
				}
			}
		}
	} else if ((uint64_t)(rem - P) < (uint64_t)P * P) {
		uint32_t r2 = rem - P;
		uint32_t i1 = r2 / P, i2 = r2 % P;
		uint32_t diblk = 0, siblk = 0;

		err = ext2_indir_step(fs, goal_grp, inode, &inode->i_block[EXT2_DIND_BLOCK], alloc, &inode_dirty, &diblk);
		if (err == 0 && diblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, diblk, buf);
			if (err == 0) {
				uint32_t orig1 = buf[i1];
				err = ext2_indir_step(fs, goal_grp, inode, &buf[i1], alloc, &inode_dirty, &siblk);
				if (err == 0 && buf[i1] != orig1) {
					err = fs->bio.write_blk(fs->bio_ctx, diblk, buf, true);
				}
			}
		}
		if (err == 0 && siblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, siblk, buf);
			if (err == 0) {
				uint32_t avail = P - i2;
				uint32_t cap = max_blks < avail ? max_blks : avail;

				if (buf[i2] == 0 && alloc) {
					err = ext2_alloc_leaf_run(fs, goal_grp, inode, &buf[i2], cap,
					    zero_data, &inode_dirty, &pblk, &run);
					if (err == 0) {
						err = fs->bio.write_blk(fs->bio_ctx, siblk, buf, true);
					}
				} else {
					pblk = buf[i2];
					if (pblk != 0) {
						while (run < cap && buf[i2 + run] == pblk + run) {
							run++;
						}
					}
				}
			}
		}
	} else {
		uint64_t r3 = (uint64_t)rem - P - (uint64_t)P * P;
		if (r3 >= (uint64_t)P * P * P) {
			return EFBIG;
		}
		uint32_t i1 = (uint32_t)(r3 / ((uint64_t)P * P));
		uint32_t i2 = (uint32_t)((r3 / P) % P);
		uint32_t i3 = (uint32_t)(r3 % P);
		uint32_t tiblk = 0, diblk = 0, siblk = 0;

		err = ext2_indir_step(fs, goal_grp, inode, &inode->i_block[EXT2_TIND_BLOCK], alloc, &inode_dirty, &tiblk);
		if (err == 0 && tiblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, tiblk, buf);
			if (err == 0) {
				uint32_t orig = buf[i1];
				err = ext2_indir_step(fs, goal_grp, inode, &buf[i1], alloc, &inode_dirty, &diblk);
				if (err == 0 && buf[i1] != orig) {
					err = fs->bio.write_blk(fs->bio_ctx, tiblk, buf, true);
				}
			}
		}
		if (err == 0 && diblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, diblk, buf);
			if (err == 0) {
				uint32_t orig = buf[i2];
				err = ext2_indir_step(fs, goal_grp, inode, &buf[i2], alloc, &inode_dirty, &siblk);
				if (err == 0 && buf[i2] != orig) {
					err = fs->bio.write_blk(fs->bio_ctx, diblk, buf, true);
				}
			}
		}
		if (err == 0 && siblk != 0) {
			err = fs->bio.read_blk(fs->bio_ctx, siblk, buf);
			if (err == 0) {
				uint32_t avail = P - i3;
				uint32_t cap = max_blks < avail ? max_blks : avail;

				if (buf[i3] == 0 && alloc) {
					err = ext2_alloc_leaf_run(fs, goal_grp, inode, &buf[i3], cap,
					    zero_data, &inode_dirty, &pblk, &run);
					if (err == 0) {
						err = fs->bio.write_blk(fs->bio_ctx, siblk, buf, true);
					}
				} else {
					pblk = buf[i3];
					if (pblk != 0) {
						while (run < cap && buf[i3 + run] == pblk + run) {
							run++;
						}
					}
				}
			}
		}
	}

finish:
	/* Always persist newly linked indirect/data blocks on inode even on mid-tree ENOSPC so nothing leaks */
	if (inode_dirty) {
		if (!defer_inode || err != 0) {
			int werr = ext2_inode_write(fs, ino, inode);
			if (err == 0) {
				err = werr;
			}
			if (inode_dirty_out != NULL) {
				*inode_dirty_out = false;
			}
		} else if (inode_dirty_out != NULL) {
			*inode_dirty_out = true;
		}
	} else if (inode_dirty_out != NULL) {
		*inode_dirty_out = false;
	}
	if (err == 0) {
		*pblk_out = pblk;
		if (run_out != NULL) {
			*run_out = run;
		}
	}
	return err;
}

int
ext2_bmap(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    uint32_t lblk, bool alloc, uint32_t *pblk_out, uint32_t *run_out)
{
	return ext2_bmap_ex(fs, ino, inode, lblk, alloc ? 1u : 64u,
	    alloc ? EXT2_BMAP_ALLOC : 0u, pblk_out, run_out, NULL);
}

/* Recursively free blocks at depth (1=single, 2=double, 3=triple) using scratch slots S_WORK/S_BR1/S_BR2 */
static int
ext2_free_branch(struct ext2_fs *fs, struct ext2_inode *inode, uint32_t *slot_ptr,
    int depth, uint64_t base_lblk, uint64_t keep_blks)
{
	uint32_t blk = *slot_ptr;
	uint32_t P = fs->ptrs_per_blk;
	uint64_t span = 1ULL;
	uint32_t *buf;
	bool dirty = false, any_left = false;
	int err = 0;

	if (blk == 0) {
		return 0;
	}
	for (int d = 0; d < depth; d++) {
		span *= P;
	}
	if (base_lblk + span <= keep_blks) {
		return 0;
	}
	if (depth == 0) {
		err = ext2_block_free(fs, blk);
		if (err == 0) {
			*slot_ptr = 0;
			if (inode->i_blocks >= fs->sectors_per_blk) {
				inode->i_blocks -= fs->sectors_per_blk;
			}
		}
		return err;
	}

	/* depth 1 -> S_WORK, depth 2 -> S_BR1, depth 3 -> S_BR2 (no allocation during truncate/reclaim!) */
	buf = (uint32_t *)fs->scratch[(depth == 1) ? S_WORK : (depth == 2) ? S_BR1 : S_BR2];
	err = fs->bio.read_blk(fs->bio_ctx, blk, buf);
	if (err == 0) {
		uint64_t child_span = span / P;
		for (uint32_t i = 0; i < P && err == 0; i++) {
			uint64_t child_base = base_lblk + (uint64_t)i * child_span;
			if (buf[i] != 0) {
				if (child_base + child_span > keep_blks) {
					uint32_t before = buf[i];
					err = ext2_free_branch(fs, inode, &buf[i], depth - 1, child_base, keep_blks);
					if (buf[i] != before) {
						dirty = true;
					}
				}
				if (buf[i] != 0) {
					any_left = true;
				}
			}
		}
		if (err == 0) {
			if (!any_left) {
				err = ext2_block_free(fs, blk);
				if (err == 0) {
					*slot_ptr = 0;
					if (inode->i_blocks >= fs->sectors_per_blk) {
						inode->i_blocks -= fs->sectors_per_blk;
					}
				}
			} else if (dirty) {
				err = fs->bio.write_blk(fs->bio_ctx, blk, buf, true);
			}
		}
	}
	return err;
}

int
ext2_truncate_blocks(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode, uint64_t new_size)
{
	uint64_t keep_blks = (new_size + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ;
	uint64_t P = fs->ptrs_per_blk;
	int err = 0;

	if (fs->rdonly) {
		return EROFS;
	}
	if (ext2_is_fast_symlink(fs, inode)) {
		return 0;
	}
	/* Zero tail bytes of the partial last block when shrinking mid-block */
	if ((new_size % EXT2_BLK_SZ) != 0 && new_size < ext2_inode_size(inode)) {
		uint32_t last_lblk = (uint32_t)(new_size / EXT2_BLK_SZ);
		uint32_t pblk = 0;
		err = ext2_bmap(fs, ino, inode, last_lblk, false, &pblk, NULL);
		if (err == 0 && pblk != 0) {
			uint8_t *buf = fs->scratch[S_LEAF];
			err = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
			if (err == 0) {
				uint32_t off = (uint32_t)(new_size % EXT2_BLK_SZ);
				memset(buf + off, 0, EXT2_BLK_SZ - off);
				err = fs->bio.write_blk(fs->bio_ctx, pblk, buf, false);
			}
		}
	}

	for (uint32_t i = 0; i < EXT2_NDIR_BLOCKS && err == 0; i++) {
		if (i >= keep_blks && inode->i_block[i] != 0) {
			err = ext2_free_branch(fs, inode, &inode->i_block[i], 0, i, keep_blks);
		}
	}
	if (err == 0) {
		err = ext2_free_branch(fs, inode, &inode->i_block[EXT2_IND_BLOCK], 1, EXT2_NDIR_BLOCKS, keep_blks);
	}
	if (err == 0) {
		err = ext2_free_branch(fs, inode, &inode->i_block[EXT2_DIND_BLOCK], 2, EXT2_NDIR_BLOCKS + P, keep_blks);
	}
	if (err == 0) {
		err = ext2_free_branch(fs, inode, &inode->i_block[EXT2_TIND_BLOCK], 3, EXT2_NDIR_BLOCKS + P + P * P, keep_blks);
	}
	if (err == 0) {
		ext2_inode_set_size(inode, new_size);
		err = ext2_inode_write(fs, ino, inode);
	}
	return err;
}

/* ---- Directory operations (use scratch[S_BR1] so ext2_bmap can freely use scratch[S_WORK]) ---- */

int
ext2_dir_lookup(struct ext2_fs *fs, const struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t *ino_out, uint8_t *ftype_out)
{
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];

	if (namelen == 0 || namelen > EXT2_NAME_LEN) {
		return ENOENT;
	}
	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		struct ext2_inode tmp = *dir;

		int berr = ext2_bmap(fs, 0, &tmp, lb, false, &pblk, NULL);
		if (berr != 0) {
			return berr;
		}
		if (pblk == 0) {
			continue;
		}
		berr = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (berr != 0) {
			return berr;
		}
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			const struct ext2_dir_entry_2 *de = (const struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode != 0 && de->name_len == namelen && memcmp(de->name, name, namelen) == 0) {
				*ino_out = de->inode;
				if (ftype_out != NULL) {
					*ftype_out = de->file_type;
				}
				return 0;
			}
			off += de->rec_len;
		}
	}
	return ENOENT;
}

int
ext2_dir_add(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t child_ino, uint8_t ftype)
{
	uint16_t need;
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];
	int err = 0;

	if (fs->rdonly) {
		return EROFS;
	}
	if (namelen == 0 || namelen > EXT2_NAME_LEN) {
		return EINVAL;
	}
	need = EXT2_DIR_REC_LEN(namelen);

	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		err = ext2_bmap(fs, dir_ino, dir, lb, false, &pblk, NULL);
		if (err != 0) {
			return err;
		}
		if (pblk == 0) {
			continue;
		}
		err = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (err != 0) {
			return err;
		}
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			struct ext2_dir_entry_2 *de = (struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode == 0 && de->rec_len >= need) {
				de->inode = child_ino;
				de->name_len = (uint8_t)namelen;
				de->file_type = ftype;
				memcpy(de->name, name, namelen);
				return fs->bio.write_blk(fs->bio_ctx, pblk, buf, true);
			}
			if (de->inode != 0) {
				uint16_t actual = EXT2_DIR_REC_LEN(de->name_len);
				if (de->rec_len >= actual + need) {
					struct ext2_dir_entry_2 *nde = (struct ext2_dir_entry_2 *)(buf + off + actual);
					nde->inode = child_ino;
					nde->rec_len = (uint16_t)(de->rec_len - actual);
					nde->name_len = (uint8_t)namelen;
					nde->file_type = ftype;
					memcpy(nde->name, name, namelen);
					de->rec_len = actual;
					return fs->bio.write_blk(fs->bio_ctx, pblk, buf, true);
				}
			}
			off += de->rec_len;
		}
	}

	/* Append a new directory block */
	{
		uint32_t pblk = 0;
		struct ext2_dir_entry_2 *de = (struct ext2_dir_entry_2 *)buf;

		err = ext2_bmap(fs, dir_ino, dir, nblks, true, &pblk, NULL);
		if (err != 0) {
			return err;
		}
		memset(buf, 0, EXT2_BLK_SZ);
		de->inode = child_ino;
		de->rec_len = (uint16_t)EXT2_BLK_SZ;
		de->name_len = (uint8_t)namelen;
		de->file_type = ftype;
		memcpy(de->name, name, namelen);
		err = fs->bio.write_blk(fs->bio_ctx, pblk, buf, true);
		if (err == 0) {
			ext2_inode_set_size(dir, (uint64_t)(nblks + 1u) * EXT2_BLK_SZ);
			err = ext2_inode_write(fs, dir_ino, dir);
		}
	}
	return err;
}

int
ext2_dir_remove(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t *removed_ino)
{
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];

	if (fs->rdonly) {
		return EROFS;
	}
	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		int berr = ext2_bmap(fs, dir_ino, dir, lb, false, &pblk, NULL);
		if (berr != 0) {
			return berr;
		}
		if (pblk == 0) {
			continue;
		}
		berr = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (berr != 0) {
			return berr;
		}
		struct ext2_dir_entry_2 *prev = NULL;
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			struct ext2_dir_entry_2 *de = (struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode != 0 && de->name_len == namelen && memcmp(de->name, name, namelen) == 0) {
				if (removed_ino != NULL) {
					*removed_ino = de->inode;
				}
				if (prev != NULL) {
					prev->rec_len = (uint16_t)(prev->rec_len + de->rec_len);
				} else {
					de->inode = 0;
				}
				return fs->bio.write_blk(fs->bio_ctx, pblk, buf, true);
			}
			prev = de;
			off += de->rec_len;
		}
	}
	return ENOENT;
}

int
ext2_dir_replace(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t new_ino, uint8_t new_ftype, uint32_t *old_ino)
{
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];

	if (fs->rdonly) {
		return EROFS;
	}
	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		int berr = ext2_bmap(fs, dir_ino, dir, lb, false, &pblk, NULL);
		if (berr != 0) {
			return berr;
		}
		if (pblk == 0) {
			continue;
		}
		berr = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (berr != 0) {
			return berr;
		}
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			struct ext2_dir_entry_2 *de = (struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode != 0 && de->name_len == namelen && memcmp(de->name, name, namelen) == 0) {
				if (old_ino != NULL) {
					*old_ino = de->inode;
				}
				de->inode = new_ino;
				de->file_type = new_ftype;
				return fs->bio.write_blk(fs->bio_ctx, pblk, buf, true);
			}
			off += de->rec_len;
		}
	}
	return ENOENT;
}

int
ext2_dir_isempty(struct ext2_fs *fs, const struct ext2_inode *dir)
{
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];

	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		struct ext2_inode tmp = *dir;

		int err = ext2_bmap(fs, 0, &tmp, lb, false, &pblk, NULL);
		if (err != 0) {
			return err;
		}
		if (pblk == 0) {
			continue;
		}
		err = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (err != 0) {
			return err;
		}
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			const struct ext2_dir_entry_2 *de = (const struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode != 0) {
				bool is_dot = (de->name_len == 1 && de->name[0] == '.');
				bool is_dotdot = (de->name_len == 2 && de->name[0] == '.' && de->name[1] == '.');
				if (!is_dot && !is_dotdot) {
					return ENOTEMPTY;
				}
			}
			off += de->rec_len;
		}
	}
	return 0;
}

int
ext2_dir_find_name(struct ext2_fs *fs, const struct ext2_inode *dir,
    uint32_t target_ino, char *name_out, size_t cap)
{
	uint64_t dsize = ext2_inode_size(dir);
	uint32_t nblks = (uint32_t)((dsize + EXT2_BLK_SZ - 1u) / EXT2_BLK_SZ);
	uint8_t *buf = fs->scratch[S_BR1];

	for (uint32_t lb = 0; lb < nblks; lb++) {
		uint32_t pblk = 0;
		struct ext2_inode tmp = *dir;

		int berr = ext2_bmap(fs, 0, &tmp, lb, false, &pblk, NULL);
		if (berr != 0) {
			return berr;
		}
		if (pblk == 0) {
			continue;
		}
		berr = fs->bio.read_blk(fs->bio_ctx, pblk, buf);
		if (berr != 0) {
			return berr;
		}
		for (uint32_t off = 0; off + 8u <= EXT2_BLK_SZ;) {
			const struct ext2_dir_entry_2 *de = (const struct ext2_dir_entry_2 *)(buf + off);
			if (de->rec_len < 8u || off + de->rec_len > EXT2_BLK_SZ) {
				break;
			}
			if (de->inode == target_ino) {
				bool is_dot = (de->name_len == 1 && de->name[0] == '.');
				bool is_dotdot = (de->name_len == 2 && de->name[0] == '.' && de->name[1] == '.');
				if (!is_dot && !is_dotdot) {
					size_t copy = de->name_len < cap - 1 ? de->name_len : cap - 1;
					memcpy(name_out, de->name, copy);
					name_out[copy] = '\0';
					return 0;
				}
			}
			off += de->rec_len;
		}
	}
	return ENOENT;
}

/* ---- Standard Linux ext2 Extended Attributes (i_file_acl 4 KiB block, CoW-safe) ---- */

#define NAME_HASH_SHIFT   5u
#define VALUE_HASH_SHIFT  16u
#define BLOCK_HASH_SHIFT  16u

static uint32_t
ext2_xattr_hash_entry(const struct ext2_xattr_entry *entry, const uint32_t *data)
{
	uint32_t hash = 0;
	const unsigned char *name = (const unsigned char *)entry->e_name;

	for (uint32_t n = entry->e_name_len; n > 0; n--) {
		hash = (hash << NAME_HASH_SHIFT) ^ (hash >> (32u - NAME_HASH_SHIFT)) ^ *name++;
	}
	if (entry->e_value_block == 0 && entry->e_value_size != 0) {
		uint32_t words = (entry->e_value_size + EXT2_XATTR_ROUND) >> EXT2_XATTR_PAD_BITS;
		for (uint32_t i = 0; i < words; i++) {
			hash = (hash << VALUE_HASH_SHIFT) ^ (hash >> (32u - VALUE_HASH_SHIFT)) ^ data[i];
		}
	}
	return hash;
}

static void
ext2_xattr_rehash_block(uint8_t *blk)
{
	struct ext2_xattr_header *hdr = (struct ext2_xattr_header *)blk;
	uint32_t hash = 0;
	uint32_t off = sizeof(struct ext2_xattr_header);

	while (off + 4u <= EXT2_BLK_SZ && *(uint32_t *)(blk + off) != 0) {
		struct ext2_xattr_entry *e = (struct ext2_xattr_entry *)(blk + off);
		const uint32_t *val = (e->e_value_size != 0) ? (const uint32_t *)(blk + e->e_value_offs) : NULL;
		e->e_hash = ext2_xattr_hash_entry(e, val);
		if (e->e_hash == 0) {
			hash = 0;
			break;
		}
		hash = (hash << BLOCK_HASH_SHIFT) ^ (hash >> (32u - BLOCK_HASH_SHIFT)) ^ e->e_hash;
		off += EXT2_XATTR_LEN(e->e_name_len);
	}
	hdr->h_hash = hash;
}

int
ext2_xattr_get(struct ext2_fs *fs, const struct ext2_inode *inode,
    const char *name, void *buf, size_t buf_len, size_t *out_len)
{
	size_t nlen = strlen(name);
	uint8_t *blk = fs->scratch[S_WORK];
	int err;

	if (inode->i_file_acl == 0 || nlen == 0 || nlen > 255) {
		return ENOATTR;
	}
	err = fs->bio.read_blk(fs->bio_ctx, inode->i_file_acl, blk);
	if (err != 0) {
		return err;
	}
	const struct ext2_xattr_header *hdr = (const struct ext2_xattr_header *)blk;
	if (hdr->h_magic != EXT2_XATTR_MAGIC) {
		return ENOATTR;
	}
	uint32_t off = sizeof(struct ext2_xattr_header);
	while (off + 4u <= EXT2_BLK_SZ && *(const uint32_t *)(blk + off) != 0) {
		const struct ext2_xattr_entry *e = (const struct ext2_xattr_entry *)(blk + off);
		uint32_t elen = EXT2_XATTR_LEN(e->e_name_len);
		if (off + elen > EXT2_BLK_SZ) {
			break;
		}
		if (e->e_name_index == EXT2_XATTR_INDEX_USER &&
		    e->e_name_len == nlen && memcmp(e->e_name, name, nlen) == 0) {
			*out_len = e->e_value_size;
			if (buf == NULL) {
				return 0;
			}
			if (buf_len < e->e_value_size) {
				return ERANGE;
			}
			if (e->e_value_size > 0 &&
			    (uint32_t)e->e_value_offs + e->e_value_size <= EXT2_BLK_SZ) {
				memcpy(buf, blk + e->e_value_offs, e->e_value_size);
			}
			return 0;
		}
		off += elen;
	}
	return ENOATTR;
}

int
ext2_xattr_list(struct ext2_fs *fs, const struct ext2_inode *inode,
    char *buf, size_t buf_len, size_t *out_len)
{
	uint8_t *blk = fs->scratch[S_WORK];
	size_t total = 0;
	int err;

	*out_len = 0;
	if (inode->i_file_acl == 0) {
		return 0;
	}
	err = fs->bio.read_blk(fs->bio_ctx, inode->i_file_acl, blk);
	if (err != 0) {
		return err;
	}
	const struct ext2_xattr_header *hdr = (const struct ext2_xattr_header *)blk;
	if (hdr->h_magic != EXT2_XATTR_MAGIC) {
		return 0;
	}
	uint32_t off = sizeof(struct ext2_xattr_header);
	while (off + 4u <= EXT2_BLK_SZ && *(const uint32_t *)(blk + off) != 0) {
		const struct ext2_xattr_entry *e = (const struct ext2_xattr_entry *)(blk + off);
		uint32_t elen = EXT2_XATTR_LEN(e->e_name_len);
		if (off + elen > EXT2_BLK_SZ) {
			break;
		}
		if (e->e_name_index == EXT2_XATTR_INDEX_USER) {
			size_t need = (size_t)e->e_name_len + 1u;
			if (buf != NULL) {
				if (total + need > buf_len) {
					return ERANGE;
				}
				memcpy(buf + total, e->e_name, e->e_name_len);
				buf[total + e->e_name_len] = '\0';
			}
			total += need;
		}
		off += elen;
	}
	*out_len = total;
	return 0;
}

/* Drop one reference to xblk: decrement h_refcount if shared, free block if last reference */
static int
ext2_xattr_release_block(struct ext2_fs *fs, uint32_t xblk)
{
	uint8_t *blk = fs->scratch[S_BR2];
	int err = fs->bio.read_blk(fs->bio_ctx, xblk, blk);
	if (err != 0) {
		return err;
	}
	struct ext2_xattr_header *hdr = (struct ext2_xattr_header *)blk;
	if (hdr->h_magic == EXT2_XATTR_MAGIC && hdr->h_refcount > 1u) {
		hdr->h_refcount--;
		return fs->bio.write_blk(fs->bio_ctx, xblk, blk, true);
	}
	return ext2_block_free(fs, xblk);
}

/* Rebuild xattr block cleanly into scratch[S_BR1] from scratch[S_WORK], CoW-safe if h_refcount > 1 */
static int
ext2_xattr_modify(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    const char *name, const void *val, size_t val_len, int flags, bool remove)
{
	size_t nlen = strlen(name);
	uint8_t *oldblk = fs->scratch[S_WORK];
	uint8_t *newblk = fs->scratch[S_BR1];
	bool found = false, shared = false;
	uint32_t out_off = sizeof(struct ext2_xattr_header);
	uint32_t val_end = EXT2_BLK_SZ;
	uint32_t count = 0;
	int err = 0;

	if (fs->rdonly) {
		return EROFS;
	}
	if (nlen == 0 || nlen > 255) {
		return EINVAL;
	}
	if (!remove && val_len > EXT2_BLK_SZ - sizeof(struct ext2_xattr_header) - EXT2_XATTR_LEN(nlen) - 4u) {
		return ENOSPC;
	}

	memset(newblk, 0, EXT2_BLK_SZ);
	{
		struct ext2_xattr_header *nh = (struct ext2_xattr_header *)newblk;
		nh->h_magic = EXT2_XATTR_MAGIC;
		nh->h_refcount = 1u;
		nh->h_blocks = 1u;
	}

	if (inode->i_file_acl != 0) {
		err = fs->bio.read_blk(fs->bio_ctx, inode->i_file_acl, oldblk);
		if (err != 0) {
			return err;
		}
		const struct ext2_xattr_header *oh = (const struct ext2_xattr_header *)oldblk;
		if (oh->h_magic == EXT2_XATTR_MAGIC) {
			shared = (oh->h_refcount > 1u);
			uint32_t off = sizeof(struct ext2_xattr_header);
			while (off + 4u <= EXT2_BLK_SZ && *(const uint32_t *)(oldblk + off) != 0) {
				const struct ext2_xattr_entry *oe = (const struct ext2_xattr_entry *)(oldblk + off);
				uint32_t oelen = EXT2_XATTR_LEN(oe->e_name_len);
				if (off + oelen > EXT2_BLK_SZ) {
					break;
				}
				if (oe->e_name_index == EXT2_XATTR_INDEX_USER &&
				    oe->e_name_len == nlen && memcmp(oe->e_name, name, nlen) == 0) {
					found = true;
				} else {
					uint32_t vsz = EXT2_XATTR_SIZE(oe->e_value_size);
					if (vsz > val_end || out_off + oelen + 4u > val_end - vsz) {
						return ENOSPC;
					}
					val_end -= vsz;
					struct ext2_xattr_entry *ne = (struct ext2_xattr_entry *)(newblk + out_off);
					ne->e_name_len = oe->e_name_len;
					ne->e_name_index = oe->e_name_index;
					ne->e_value_offs = (uint16_t)(oe->e_value_size ? val_end : 0);
					ne->e_value_block = 0;
					ne->e_value_size = oe->e_value_size;
					memcpy(ne->e_name, oe->e_name, oe->e_name_len);
					if (oe->e_value_size > 0 && (uint32_t)oe->e_value_offs + oe->e_value_size <= EXT2_BLK_SZ) {
						memcpy(newblk + val_end, oldblk + oe->e_value_offs, oe->e_value_size);
					}
					out_off += oelen;
					count++;
				}
				off += oelen;
			}
		}
	}

	if (remove) {
		if (!found) {
			return ENOATTR;
		}
	} else {
		if (found && (flags & EXT2_XATTR_CREATE)) {
			return EEXIST;
		}
		if (!found && (flags & EXT2_XATTR_REPLACE)) {
			return ENOATTR;
		}
		uint32_t elen = EXT2_XATTR_LEN(nlen);
		uint32_t vsz = EXT2_XATTR_SIZE(val_len);
		if (vsz > val_end || out_off + elen + 4u > val_end - vsz) {
			return ENOSPC;
		}
		val_end -= vsz;
		struct ext2_xattr_entry *ne = (struct ext2_xattr_entry *)(newblk + out_off);
		ne->e_name_len = (uint8_t)nlen;
		ne->e_name_index = EXT2_XATTR_INDEX_USER;
		ne->e_value_offs = (uint16_t)(val_len ? val_end : 0);
		ne->e_value_block = 0;
		ne->e_value_size = (uint32_t)val_len;
		memcpy(ne->e_name, name, nlen);
		if (val_len > 0) {
			memcpy(newblk + val_end, val, val_len);
		}
		out_off += elen;
		count++;
	}

	if (count == 0) {
		if (inode->i_file_acl != 0) {
			uint32_t fblk = inode->i_file_acl;
			inode->i_file_acl = 0;
			if (inode->i_blocks >= fs->sectors_per_blk) {
				inode->i_blocks -= fs->sectors_per_blk;
			}
			err = ext2_inode_write(fs, ino, inode);
			if (err == 0) {
				err = ext2_xattr_release_block(fs, fblk);
			}
		}
		return err;
	}

	ext2_xattr_rehash_block(newblk);
	if (inode->i_file_acl == 0 || shared) {
		uint32_t old_acl = inode->i_file_acl;
		uint32_t goal_grp = (ino >= 1u) ? ((ino - 1u) / fs->sb.s_inodes_per_group) : 0;
		uint32_t xblk = 0;

		err = ext2_block_alloc(fs, goal_grp, &xblk);
		if (err != 0) {
			return err;
		}
		err = fs->bio.write_blk(fs->bio_ctx, xblk, newblk, true);
		if (err != 0) {
			(void)ext2_block_free(fs, xblk);
			return err;
		}
		inode->i_file_acl = xblk;
		if (old_acl == 0) {
			inode->i_blocks += fs->sectors_per_blk;
		}
		if ((fs->sb.s_feature_compat & EXT2_FEATURE_COMPAT_EXT_ATTR) == 0) {
			fs->sb.s_feature_compat |= EXT2_FEATURE_COMPAT_EXT_ATTR;
			fs->sb_dirty = true;
		}
		err = ext2_inode_write(fs, ino, inode);
		if (err == 0 && old_acl != 0) {
			err = ext2_xattr_release_block(fs, old_acl);
		}
		return err;
	}
	return fs->bio.write_blk(fs->bio_ctx, inode->i_file_acl, newblk, true);
}

int
ext2_xattr_set(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    const char *name, const void *val, size_t val_len, int flags)
{
	return ext2_xattr_modify(fs, ino, inode, name, val, val_len, flags, false);
}

int
ext2_xattr_remove(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    const char *name)
{
	return ext2_xattr_modify(fs, ino, inode, name, NULL, 0, 0, true);
}

int
ext2_xattr_free_all(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode)
{
	uint32_t fblk = inode->i_file_acl;
	int err;

	if (fblk == 0) {
		return 0;
	}
	inode->i_file_acl = 0;
	if (inode->i_blocks >= fs->sectors_per_blk) {
		inode->i_blocks -= fs->sectors_per_blk;
	}
	err = ext2_inode_write(fs, ino, inode);
	if (err == 0) {
		err = ext2_xattr_release_block(fs, fblk);
	}
	return err;
}
