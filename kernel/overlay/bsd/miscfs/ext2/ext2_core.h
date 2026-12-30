/*
 * Portable ext2 on-disk engine shared by XNU VFS (ext2_vfsops.c / ext2_vnops.c)
 * and the host unit test harness (tests/ext2_driver_test.c).
 */
#ifndef _MISCFS_EXT2_CORE_H_
#define _MISCFS_EXT2_CORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ext2_format.h"

/* Flags for ext2_xattr_set */
#define EXT2_XATTR_CREATE       0x01
#define EXT2_XATTR_REPLACE      0x02

/* Flags for ext2_bmap_ex */
#define EXT2_BMAP_ALLOC         0x01u   /* allocate missing blocks */
#define EXT2_BMAP_NOZERO_DATA   0x02u   /* skip zero-fill of newly allocated leaf data blocks */
#define EXT2_BMAP_DEFER_INODE   0x04u   /* leave inode write to caller (sets *inode_dirty_out) */

struct ext2_bio {
	int (*read_blk)(void *ctx, uint32_t blk, void *buf);
	int (*write_blk)(void *ctx, uint32_t blk, const void *buf, bool sync);
	int (*sync_dev)(void *ctx);
	uint32_t (*now_sec)(void *ctx);
};

/* Preallocated 4 KiB scratch buffers (guarded by mount em_lock) so pageout never blocks in kalloc */
#define EXT2_SCRATCH_COUNT      5u

struct ext2_fs {
	struct ext2_bio         bio;
	void                   *bio_ctx;
	struct ext2_super_block sb;
	struct ext2_group_desc *groups;
	uint8_t                *scratch[EXT2_SCRATCH_COUNT];
	uint32_t                block_size;     /* 4096 */
	uint32_t                ptrs_per_blk;   /* 1024 */
	uint32_t                inode_size;     /* 128 or 256 */
	uint32_t                inodes_per_blk; /* block_size / inode_size */
	uint32_t                ngroups;
	uint32_t                gdt_blocks;
	uint32_t                sectors_per_blk;/* block_size / 512 = 8 */
	bool                    sb_dirty;
	bool                    gdt_dirty;
	bool                    rdonly;
};

static inline bool
ext2_is_fast_symlink(const struct ext2_fs *fs, const struct ext2_inode *inode)
{
	uint32_t acl_sectors;

	if ((inode->i_mode & EXT2_S_IFMT) != EXT2_S_IFLNK) {
		return false;
	}
	acl_sectors = (inode->i_file_acl != 0) ? fs->sectors_per_blk : 0u;
	return inode->i_blocks <= acl_sectors;
}

int  ext2_fs_open(struct ext2_fs *fs, const struct ext2_bio *bio, void *ctx, bool rdonly, bool *was_dirty);
int  ext2_fs_sync(struct ext2_fs *fs);
int  ext2_fs_close(struct ext2_fs *fs);

int  ext2_inode_read(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *out);
int  ext2_inode_write(struct ext2_fs *fs, uint32_t ino, const struct ext2_inode *in);
int  ext2_inode_alloc(struct ext2_fs *fs, uint32_t parent_ino, bool is_dir, uint32_t *ino_out);
int  ext2_inode_free(struct ext2_fs *fs, uint32_t ino, bool is_dir);

int  ext2_block_alloc(struct ext2_fs *fs, uint32_t goal_group, uint32_t *blk_out);
int  ext2_block_alloc_ex(struct ext2_fs *fs, uint32_t goal_group, bool zero_init,
    uint32_t max_count, uint32_t *blk_out, uint32_t *got_count);
int  ext2_block_free(struct ext2_fs *fs, uint32_t blk);

int  ext2_bmap(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    uint32_t lblk, bool alloc, uint32_t *pblk_out, uint32_t *run_out);
int  ext2_bmap_ex(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    uint32_t lblk, uint32_t max_blks, uint32_t flags,
    uint32_t *pblk_out, uint32_t *run_out, bool *inode_dirty_out);
int  ext2_truncate_blocks(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode, uint64_t new_size);

int  ext2_dir_lookup(struct ext2_fs *fs, const struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t *ino_out, uint8_t *ftype_out);
int  ext2_dir_add(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t child_ino, uint8_t ftype);
int  ext2_dir_remove(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t *removed_ino);
int  ext2_dir_replace(struct ext2_fs *fs, uint32_t dir_ino, struct ext2_inode *dir,
    const char *name, size_t namelen, uint32_t new_ino, uint8_t new_ftype, uint32_t *old_ino);
int  ext2_dir_isempty(struct ext2_fs *fs, const struct ext2_inode *dir);
int  ext2_dir_find_name(struct ext2_fs *fs, const struct ext2_inode *dir,
    uint32_t target_ino, char *name_out, size_t cap);

int  ext2_xattr_get(struct ext2_fs *fs, const struct ext2_inode *inode,
    const char *name, void *buf, size_t buf_len, size_t *out_len);
int  ext2_xattr_set(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    const char *name, const void *val, size_t val_len, int flags);
int  ext2_xattr_remove(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode,
    const char *name);
int  ext2_xattr_list(struct ext2_fs *fs, const struct ext2_inode *inode,
    char *buf, size_t buf_len, size_t *out_len);
int  ext2_xattr_free_all(struct ext2_fs *fs, uint32_t ino, struct ext2_inode *inode);

#endif /* _MISCFS_EXT2_CORE_H_ */
