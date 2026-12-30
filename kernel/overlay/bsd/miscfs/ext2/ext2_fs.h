/*
 * XNU VFS/UBC wrapper definitions for the ext2 read-write filesystem.
 */
#ifndef _MISCFS_EXT2_FS_H_
#define _MISCFS_EXT2_FS_H_

#include <kern/locks.h>
#include <sys/mount_internal.h>
#include <sys/vnode_internal.h>
#include "ext2_core.h"

#define EXT2_HASH_SIZE          512u
#define EXT2_BCACHE_SLOTS       1024u           /* 4 MiB write-through metadata block cache */
#define EXT2_BCACHE_BUCKETS     1024u
#define EXT2_BCACHE_NONE        (-1)
#define EXT2_N_CREATING         0x1u
#define EXT2_N_WANTED           0x2u
#define EXT2_XATTR_BSDFLAGS     "hakios.bsdflags"

struct ext2_mount;

struct ext2_bc_entry {
	uint32_t                bc_blk;
	bool                    bc_valid;
	int32_t                 bc_hnext;
	int32_t                 bc_lru_prev;
	int32_t                 bc_lru_next;
};

struct ext2_node {
	struct ext2_mount      *en_mount;
	uint32_t                en_ino;
	uint32_t                en_parent_ino;  /* cached for active files; dirs also have '..' on disk */
	uint32_t                en_state;
	uint32_t                en_bsdflags;    /* cached extra BSD flags (UF_HIDDEN / UF_OPAQUE) */
	bool                    en_bsdflags_loaded;
	enum vtype              en_type;
	vnode_t                 en_vp;
	uint32_t                en_vid;
	lck_rw_t                en_io_lock;     /* serializes read/write/truncate; always outside em_lock */
	struct ext2_inode       en_inode;
	struct ext2_node       *en_hnext;
	bool                    en_hashed;
	bool                    en_dirty;
};

struct ext2_mount {
	mount_t                 em_mp;
	vnode_t                 em_devvp;
	struct ext2_fs          em_fs;
	lck_mtx_t               em_lock;        /* guards em_fs metadata and em_hash */
	lck_mtx_t               em_rename_lock; /* serializes cross-directory rename */
	lck_mtx_t               em_bcache_lock; /* leaf lock guarding 4 MiB metadata block cache */
	struct ext2_node      **em_hash;
	uint8_t                *em_bcache_data;
	struct ext2_bc_entry   *em_bcache_meta;
	int32_t                *em_bcache_hash;
	int32_t                 em_bcache_head;
	int32_t                 em_bcache_tail;
	uint32_t                em_dev_dirty;   /* atomic: 1 if any write since last DKIOCSYNCHRONIZECACHE */
	uint64_t                em_stat_hits;
	uint64_t                em_stat_misses;
	uint64_t                em_stat_bio_reads;
	uint64_t                em_stat_bio_writes;
	uint64_t                em_stat_dev_syncs;
	uint64_t                em_stat_syncer_runs;
	uint64_t                em_stat_vfs_syncs;
	uint64_t                em_stat_fsyncs;
	uint64_t                em_stat_lookups;
	bool                    em_owns_devvp;
	bool                    em_syncer_stop;
	bool                    em_syncer_done;
	struct ext2_mount      *em_next;
};

#define EXT2_MP(mp)             ((struct ext2_mount *)vfs_fsprivate(mp))
#define EXT2_NODE(vp)           ((struct ext2_node *)vnode_fsnode(vp))

extern lck_grp_t                ext2_lck_grp;
extern int                    (**ext2_vnodeop_p)(void *);
extern const struct vnodeopv_desc ext2_vnodeop_opv_desc;
extern struct vfsops            ext2_vfsops;

/* Shared helpers between ext2_vfsops.c and ext2_vnops.c */
enum vtype ext2_mode_to_vtype(uint16_t mode);
uint8_t    ext2_vtype_to_ft(enum vtype vt);
uint16_t   ext2_vtype_to_ifmt(enum vtype vt);
uint32_t   ext2_now_sec(void);
int        ext2_vget_internal(struct ext2_mount *em, uint32_t ino, vnode_t dvp,
    struct componentname *cnp, uint32_t parent_hint, vnode_t *vpp);
void       ext2_bcache_invalidate_range(struct ext2_mount *em, uint32_t start_blk, uint32_t nblks);
int        ext2_sync_mount(struct ext2_mount *em, bool mark_clean);
void       ext2_sync_all(void);

#endif /* _MISCFS_EXT2_FS_H_ */
