/*
 * XNU VFS mount operations, block I/O callbacks, vnode cache, periodic syncer,
 * and clean shutdown sync for the ext2 read-write filesystem.
 */

#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <os/atomic_private.h>
#include <sys/attr.h>
#include <sys/buf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/mount_internal.h>
#include <sys/namei.h>
#include <sys/proc.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/time.h>
#include <sys/ubc.h>
#include <sys/vnode_internal.h>
#include <vfs/vfs_support.h>
#include "ext2_fs.h"

LCK_GRP_DECLARE(ext2_lck_grp, "ext2");
static LCK_MTX_DECLARE(ext2_mounts_lock, &ext2_lck_grp);
static struct ext2_mount *ext2_mounts_head;

enum vtype
ext2_mode_to_vtype(uint16_t mode)
{
	switch (mode & EXT2_S_IFMT) {
	case EXT2_S_IFREG:  return VREG;
	case EXT2_S_IFDIR:  return VDIR;
	case EXT2_S_IFLNK:  return VLNK;
	case EXT2_S_IFCHR:  return VCHR;
	case EXT2_S_IFBLK:  return VBLK;
	case EXT2_S_IFIFO:  return VFIFO;
	case EXT2_S_IFSOCK: return VSOCK;
	default:            return VBAD;
	}
}

uint8_t
ext2_vtype_to_ft(enum vtype vt)
{
	switch (vt) {
	case VREG:  return EXT2_FT_REG_FILE;
	case VDIR:  return EXT2_FT_DIR;
	case VLNK:  return EXT2_FT_SYMLINK;
	case VCHR:  return EXT2_FT_CHRDEV;
	case VBLK:  return EXT2_FT_BLKDEV;
	case VFIFO: return EXT2_FT_FIFO;
	case VSOCK: return EXT2_FT_SOCK;
	default:    return EXT2_FT_UNKNOWN;
	}
}

uint16_t
ext2_vtype_to_ifmt(enum vtype vt)
{
	switch (vt) {
	case VREG:  return EXT2_S_IFREG;
	case VDIR:  return EXT2_S_IFDIR;
	case VLNK:  return EXT2_S_IFLNK;
	case VCHR:  return EXT2_S_IFCHR;
	case VBLK:  return EXT2_S_IFBLK;
	case VFIFO: return EXT2_S_IFIFO;
	case VSOCK: return EXT2_S_IFSOCK;
	default:    return 0;
	}
}

uint32_t
ext2_now_sec(void)
{
	struct timespec ts;
	nanotime(&ts);
	return (uint32_t)ts.tv_sec;
}

/* ---- 4 MiB write-through LRU metadata block cache ---- */

static void
ext2_bcache_init(struct ext2_mount *em)
{
	em->em_bcache_data = kalloc_data(EXT2_BCACHE_SLOTS * 4096u, Z_WAITOK);
	em->em_bcache_meta = kalloc_type(struct ext2_bc_entry, EXT2_BCACHE_SLOTS, Z_WAITOK | Z_ZERO);
	em->em_bcache_hash = kalloc_data(EXT2_BCACHE_BUCKETS * sizeof(int32_t), Z_WAITOK);
	if (em->em_bcache_data == NULL || em->em_bcache_meta == NULL || em->em_bcache_hash == NULL) {
		if (em->em_bcache_data != NULL) kfree_data(em->em_bcache_data, EXT2_BCACHE_SLOTS * 4096u);
		if (em->em_bcache_meta != NULL) kfree_type(struct ext2_bc_entry, EXT2_BCACHE_SLOTS, em->em_bcache_meta);
		if (em->em_bcache_hash != NULL) kfree_data(em->em_bcache_hash, EXT2_BCACHE_BUCKETS * sizeof(int32_t));
		em->em_bcache_data = NULL;
		em->em_bcache_meta = NULL;
		em->em_bcache_hash = NULL;
		return;
	}
	for (uint32_t i = 0; i < EXT2_BCACHE_BUCKETS; i++) {
		em->em_bcache_hash[i] = EXT2_BCACHE_NONE;
	}
	for (uint32_t i = 0; i < EXT2_BCACHE_SLOTS; i++) {
		em->em_bcache_meta[i].bc_valid = false;
		em->em_bcache_meta[i].bc_hnext = EXT2_BCACHE_NONE;
		em->em_bcache_meta[i].bc_lru_prev = (i == 0) ? EXT2_BCACHE_NONE : (int32_t)(i - 1u);
		em->em_bcache_meta[i].bc_lru_next = (i + 1u == EXT2_BCACHE_SLOTS) ? EXT2_BCACHE_NONE : (int32_t)(i + 1u);
	}
	em->em_bcache_head = 0;
	em->em_bcache_tail = (int32_t)(EXT2_BCACHE_SLOTS - 1u);
}

static void
ext2_bcache_destroy(struct ext2_mount *em)
{
	if (em->em_bcache_data != NULL) {
		kfree_data(em->em_bcache_data, EXT2_BCACHE_SLOTS * 4096u);
		em->em_bcache_data = NULL;
	}
	if (em->em_bcache_meta != NULL) {
		kfree_type(struct ext2_bc_entry, EXT2_BCACHE_SLOTS, em->em_bcache_meta);
		em->em_bcache_meta = NULL;
	}
	if (em->em_bcache_hash != NULL) {
		kfree_data(em->em_bcache_hash, EXT2_BCACHE_BUCKETS * sizeof(int32_t));
		em->em_bcache_hash = NULL;
	}
}

static inline void
ext2_bcache_lru_move_head(struct ext2_mount *em, int32_t idx)
{
	struct ext2_bc_entry *m = em->em_bcache_meta;
	int32_t p, n;

	if (em->em_bcache_head == idx) {
		return;
	}
	p = m[idx].bc_lru_prev;
	n = m[idx].bc_lru_next;
	if (p != EXT2_BCACHE_NONE) m[p].bc_lru_next = n;
	if (n != EXT2_BCACHE_NONE) m[n].bc_lru_prev = p;
	if (em->em_bcache_tail == idx) em->em_bcache_tail = p;

	m[idx].bc_lru_prev = EXT2_BCACHE_NONE;
	m[idx].bc_lru_next = em->em_bcache_head;
	if (em->em_bcache_head != EXT2_BCACHE_NONE) {
		m[em->em_bcache_head].bc_lru_prev = idx;
	} else {
		em->em_bcache_tail = idx;
	}
	em->em_bcache_head = idx;
}

static inline void
ext2_bcache_hash_remove(struct ext2_mount *em, int32_t idx)
{
	struct ext2_bc_entry *m = em->em_bcache_meta;
	uint32_t b;
	int32_t *pp;

	if (!m[idx].bc_valid) {
		return;
	}
	b = m[idx].bc_blk & (EXT2_BCACHE_BUCKETS - 1u);
	for (pp = &em->em_bcache_hash[b]; *pp != EXT2_BCACHE_NONE; pp = &m[*pp].bc_hnext) {
		if (*pp == idx) {
			*pp = m[idx].bc_hnext;
			break;
		}
	}
	m[idx].bc_hnext = EXT2_BCACHE_NONE;
	m[idx].bc_valid = false;
}

static bool
ext2_bcache_get(struct ext2_mount *em, uint32_t blk, void *out)
{
	uint32_t b;
	int32_t idx;

	if (em->em_bcache_data == NULL) {
		return false;
	}
	lck_mtx_lock(&em->em_bcache_lock);
	b = blk & (EXT2_BCACHE_BUCKETS - 1u);
	for (idx = em->em_bcache_hash[b]; idx != EXT2_BCACHE_NONE; idx = em->em_bcache_meta[idx].bc_hnext) {
		if (em->em_bcache_meta[idx].bc_valid && em->em_bcache_meta[idx].bc_blk == blk) {
			memcpy(out, em->em_bcache_data + (size_t)idx * 4096u, 4096u);
			ext2_bcache_lru_move_head(em, idx);
			em->em_stat_hits++;
			lck_mtx_unlock(&em->em_bcache_lock);
			return true;
		}
	}
	em->em_stat_misses++;
	lck_mtx_unlock(&em->em_bcache_lock);
	return false;
}

static void
ext2_bcache_put(struct ext2_mount *em, uint32_t blk, const void *data)
{
	uint32_t b;
	int32_t idx;

	if (em->em_bcache_data == NULL) {
		return;
	}
	lck_mtx_lock(&em->em_bcache_lock);
	b = blk & (EXT2_BCACHE_BUCKETS - 1u);
	for (idx = em->em_bcache_hash[b]; idx != EXT2_BCACHE_NONE; idx = em->em_bcache_meta[idx].bc_hnext) {
		if (em->em_bcache_meta[idx].bc_valid && em->em_bcache_meta[idx].bc_blk == blk) {
			memcpy(em->em_bcache_data + (size_t)idx * 4096u, data, 4096u);
			ext2_bcache_lru_move_head(em, idx);
			lck_mtx_unlock(&em->em_bcache_lock);
			return;
		}
	}
	/* Evict LRU tail */
	idx = em->em_bcache_tail;
	ext2_bcache_hash_remove(em, idx);
	em->em_bcache_meta[idx].bc_blk = blk;
	em->em_bcache_meta[idx].bc_valid = true;
	em->em_bcache_meta[idx].bc_hnext = em->em_bcache_hash[b];
	em->em_bcache_hash[b] = idx;
	memcpy(em->em_bcache_data + (size_t)idx * 4096u, data, 4096u);
	ext2_bcache_lru_move_head(em, idx);
	lck_mtx_unlock(&em->em_bcache_lock);
}

void
ext2_bcache_invalidate_range(struct ext2_mount *em, uint32_t start_blk, uint32_t nblks)
{
	if (em->em_bcache_data == NULL || nblks == 0) {
		return;
	}
	lck_mtx_lock(&em->em_bcache_lock);
	for (uint32_t i = 0; i < nblks; i++) {
		uint32_t blk = start_blk + i;
		uint32_t b = blk & (EXT2_BCACHE_BUCKETS - 1u);
		int32_t idx;
		for (idx = em->em_bcache_hash[b]; idx != EXT2_BCACHE_NONE; idx = em->em_bcache_meta[idx].bc_hnext) {
			if (em->em_bcache_meta[idx].bc_valid && em->em_bcache_meta[idx].bc_blk == blk) {
				ext2_bcache_hash_remove(em, idx);
				break;
			}
		}
	}
	lck_mtx_unlock(&em->em_bcache_lock);
}

/* ---- Direct 4 KiB block I/O callbacks to the underlying block device ---- */

static int
ext2_bio_io(struct ext2_mount *em, uint32_t blk, void *buf, bool is_write)
{
	buf_t bp = buf_alloc(em->em_devvp);
	int error;

	if (bp == NULL) {
		return ENOMEM;
	}
	buf_reset(bp, is_write ? B_WRITE : B_READ);
	buf_setblkno(bp, (daddr64_t)blk * 8LL);         /* device block size is 512 B */
	buf_setlblkno(bp, (daddr64_t)blk * 8LL);
	buf_setcount(bp, 4096u);
	buf_setdataptr(bp, (uintptr_t)buf);
	if (is_write) {
		/* buf_biodone() calls vnode_writedone(bp->b_vp) on non-B_READ, non-B_RAW buffers */
		vnode_startwrite(em->em_devvp);
	}
	error = VNOP_STRATEGY(bp);
	if (error == 0) {
		error = (int)buf_biowait(bp);
	} else if (is_write) {
		vnode_writedone(em->em_devvp);
	}
	if (error == 0 && buf_resid(bp) != 0) {
		error = EIO;
	}
	buf_free(bp);
	return error;
}

static int
ext2_bio_read_blk(void *ctx, uint32_t blk, void *buf)
{
	struct ext2_mount *em = (struct ext2_mount *)ctx;
	int err;

	if (ext2_bcache_get(em, blk, buf)) {
		return 0;
	}
	em->em_stat_bio_reads++;
	err = ext2_bio_io(em, blk, buf, false);
	if (err == 0) {
		ext2_bcache_put(em, blk, buf);
	}
	return err;
}

static int
ext2_bio_write_blk(void *ctx, uint32_t blk, const void *buf, __unused bool sync)
{
	struct ext2_mount *em = (struct ext2_mount *)ctx;
	int err;

	em->em_stat_bio_writes++;
	err = ext2_bio_io(em, blk, (void *)(uintptr_t)buf, true);
	if (err == 0) {
		os_atomic_store(&em->em_dev_dirty, 1u, release);
		ext2_bcache_put(em, blk, buf);
	} else {
		ext2_bcache_invalidate_range(em, blk, 1u);
	}
	return err;
}

static int
ext2_bio_sync_dev(void *ctx)
{
	struct ext2_mount *em = (struct ext2_mount *)ctx;
	int err;

	if (!os_atomic_xchg(&em->em_dev_dirty, 0u, acq_rel)) {
		return 0;
	}
	em->em_stat_dev_syncs++;
	err = VNOP_IOCTL(em->em_devvp, DKIOCSYNCHRONIZECACHE, NULL, 0, vfs_context_kernel());
	return (err == ENOTTY) ? 0 : err;
}

static uint32_t
ext2_bio_now_sec(__unused void *ctx)
{
	return ext2_now_sec();
}

static const struct ext2_bio ext2_xnu_bio = {
	.read_blk  = ext2_bio_read_blk,
	.write_blk = ext2_bio_write_blk,
	.sync_dev  = ext2_bio_sync_dev,
	.now_sec   = ext2_bio_now_sec,
};

/* ---- Vnode hash cache & instantiation ---- */

static struct ext2_node *
ext2_hash_find_locked(struct ext2_mount *em, uint32_t ino)
{
	for (struct ext2_node *n = em->em_hash[ino & (EXT2_HASH_SIZE - 1u)]; n != NULL; n = n->en_hnext) {
		if (n->en_ino == ino) {
			return n;
		}
	}
	return NULL;
}

static void
ext2_hash_insert_locked(struct ext2_mount *em, struct ext2_node *node)
{
	uint32_t b = node->en_ino & (EXT2_HASH_SIZE - 1u);
	node->en_hnext = em->em_hash[b];
	em->em_hash[b] = node;
	node->en_hashed = true;
}

int
ext2_vget_internal(struct ext2_mount *em, uint32_t ino, vnode_t dvp,
    struct componentname *cnp, uint32_t parent_hint, vnode_t *vpp)
{
	struct ext2_node *node;
	struct vnode_fsparam param;
	vnode_t vp = NULLVP;
	int error;

	for (;;) {
		lck_mtx_lock(&em->em_lock);
		node = ext2_hash_find_locked(em, ino);
		if (node != NULL) {
			if (node->en_state & EXT2_N_CREATING) {
				node->en_state |= EXT2_N_WANTED;
				msleep(node, &em->em_lock, PINOD, "ext2_vget", NULL);
				lck_mtx_unlock(&em->em_lock);
				continue;
			}
			if (node->en_vp != NULLVP) {
				vnode_t existing = node->en_vp;
				uint32_t vid = node->en_vid;
				if (parent_hint != 0 && node->en_parent_ino == 0) {
					node->en_parent_ino = parent_hint;
				}
				lck_mtx_unlock(&em->em_lock);
				if (vnode_getwithvid(existing, vid) == 0) {
					if (dvp != NULLVP && cnp != NULL && (cnp->cn_flags & MAKEENTRY)) {
						cache_enter(dvp, existing, cnp);
					}
					*vpp = existing;
					return 0;
				}
				/* Vnode is terminating/reclaiming; yield briefly so ext2_reclaim can acquire em_lock */
				tsleep(em, PINOD, "ext2_reclaim", 1);
				continue;
			}
			node->en_state |= EXT2_N_CREATING;
			lck_mtx_unlock(&em->em_lock);
			break;
		}

		struct ext2_inode disk_in;
		error = ext2_inode_read(&em->em_fs, ino, &disk_in);
		if (error != 0) {
			lck_mtx_unlock(&em->em_lock);
			return error;
		}
		if (disk_in.i_mode == 0 || (disk_in.i_links_count == 0 && disk_in.i_dtime != 0)) {
			lck_mtx_unlock(&em->em_lock);
			return ENOENT;
		}

		node = kalloc_type(struct ext2_node, Z_WAITOK | Z_ZERO | Z_NOFAIL);
		lck_rw_init(&node->en_io_lock, &ext2_lck_grp, LCK_ATTR_NULL);
		node->en_mount = em;
		node->en_ino = ino;
		node->en_parent_ino = parent_hint;
		node->en_inode = disk_in;
		node->en_type = ext2_mode_to_vtype(disk_in.i_mode);
		node->en_state = EXT2_N_CREATING;
		ext2_hash_insert_locked(em, node);
		lck_mtx_unlock(&em->em_lock);
		break;
	}

	bool do_cache = (dvp != NULLVP && cnp != NULL && (cnp->cn_flags & MAKEENTRY));
	bzero(&param, sizeof(param));
	param.vnfs_mp = em->em_mp;
	param.vnfs_vtype = node->en_type;
	param.vnfs_str = "ext2";
	param.vnfs_dvp = do_cache ? dvp : NULLVP;
	param.vnfs_fsnode = node;
	param.vnfs_vops = ext2_vnodeop_p;
	param.vnfs_filesize = (node->en_type == VREG) ? (off_t)ext2_inode_size(&node->en_inode) : 0;
	param.vnfs_cnp = do_cache ? cnp : NULL;
	/* Enable XNU namecache for forward lookups; remove/rmdir/rename call cache_purge() */
	param.vnfs_flags = do_cache ? 0 : VNFS_NOCACHE;
	param.vnfs_markroot = (ino == EXT2_ROOT_INO);

	error = vnode_create(VNCREATE_FLAVOR, VCREATESIZE, &param, &vp);

	lck_mtx_lock(&em->em_lock);
	node->en_state &= ~EXT2_N_CREATING;
	if (error == 0) {
		node->en_vp = vp;
		node->en_vid = vnode_vid(vp);
		if (node->en_state & EXT2_N_WANTED) {
			node->en_state &= ~EXT2_N_WANTED;
			wakeup(node);
		}
		lck_mtx_unlock(&em->em_lock);
		*vpp = vp;
		return 0;
	}

	if (node->en_hashed) {
		uint32_t b = node->en_ino & (EXT2_HASH_SIZE - 1u);
		for (struct ext2_node **pp = &em->em_hash[b]; *pp != NULL; pp = &(*pp)->en_hnext) {
			if (*pp == node) {
				*pp = node->en_hnext;
				break;
			}
		}
		node->en_hashed = false;
	}
	if (node->en_state & EXT2_N_WANTED) {
		node->en_state &= ~EXT2_N_WANTED;
		wakeup(node);
	}
	lck_mtx_unlock(&em->em_lock);
	lck_rw_destroy(&node->en_io_lock, &ext2_lck_grp);
	kfree_type(struct ext2_node, node);
	return error;
}

/* ---- Flush & background syncer ---- */

static int
ext2_sync_vnode_cb(vnode_t vp, __unused void *arg)
{
	struct ext2_node *node = EXT2_NODE(vp);

	if (node == NULL) {
		return VNODE_RETURNED;
	}
	if (node->en_type == VREG && vnode_hasdirtyblks(vp)) {
		lck_rw_lock_shared(&node->en_io_lock);
		(void)cluster_push(vp, IO_SYNC);
		lck_rw_unlock_shared(&node->en_io_lock);
	}
	if (node->en_dirty) {
		struct ext2_mount *em = node->en_mount;
		lck_mtx_lock(&em->em_lock);
		if (node->en_dirty && node->en_inode.i_dtime == 0) {
			(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
			node->en_dirty = false;
		}
		lck_mtx_unlock(&em->em_lock);
	}
	return VNODE_RETURNED;
}

int
ext2_sync_mount(struct ext2_mount *em, bool mark_clean)
{
	int err;

	(void)vnode_iterate(em->em_mp, 0, ext2_sync_vnode_cb, NULL);
	lck_mtx_lock(&em->em_lock);
	if (mark_clean && !em->em_fs.rdonly) {
		em->em_fs.sb.s_state |= EXT2_VALID_FS;
		em->em_fs.sb_dirty = true;
	}
	err = ext2_fs_sync(&em->em_fs);
	lck_mtx_unlock(&em->em_lock);
	return err;
}

void
ext2_sync_all(void)
{
	mount_t busy_mps[4];
	int n = 0;

	lck_mtx_lock(&ext2_mounts_lock);
	for (struct ext2_mount *em = ext2_mounts_head; em != NULL && n < 4; em = em->em_next) {
		if (vfs_busy(em->em_mp, LK_NOWAIT) == 0) {
			busy_mps[n++] = em->em_mp;
		}
	}
	lck_mtx_unlock(&ext2_mounts_lock);

	for (int i = 0; i < n; i++) {
		struct ext2_mount *em = EXT2_MP(busy_mps[i]);
		if (em != NULL) {
			printf("ext2: syncing mounted volume before shutdown\n");
			(void)ext2_sync_mount(em, true);
		}
		vfs_unbusy(busy_mps[i]);
	}
}

static void
ext2_syncer_thread(void *arg, __unused wait_result_t wr)
{
	struct ext2_mount *em = (struct ext2_mount *)arg;

	lck_mtx_lock(&em->em_lock);
	while (!em->em_syncer_stop) {
		uint64_t deadline = 0;
		clock_interval_to_deadline(5, NSEC_PER_SEC, &deadline);
		(void)lck_mtx_sleep_deadline(&em->em_lock, LCK_SLEEP_DEFAULT,
		    (event_t)&em->em_syncer_stop, THREAD_UNINT, deadline);
		if (em->em_syncer_stop) {
			break;
		}
		em->em_stat_syncer_runs++;
		lck_mtx_unlock(&em->em_lock);
		(void)ext2_sync_mount(em, false);
		lck_mtx_lock(&em->em_lock);
	}
	em->em_syncer_done = true;
	wakeup(&em->em_syncer_done);
	lck_mtx_unlock(&em->em_lock);
}

/* ---- VFS mount operations ---- */

static int
ext2_mount(mount_t mp, vnode_t devvp, user_addr_t data, vfs_context_t ctx)
{
	struct ext2_mount *em = NULL;
	char *path = NULL;
	vnode_t vp = NULLVP;
	size_t len = 0;
	bool rdonly = vfs_isrdonly(mp);
	bool was_dirty = false;
	bool owns_devvp = (devvp == NULLVP);
	int open_flags = rdonly ? FREAD : (FREAD | FWRITE);
	int error = 0;

	if (vfs_isupdate(mp)) {
		return 0;
	}
	if (devvp != NULLVP) {
		vp = devvp;
	} else {
		if (data == USER_ADDR_NULL) {
			return EINVAL;
		}
		path = kalloc_data(MAXPATHLEN, Z_WAITOK);
		if (path == NULL) {
			return ENOMEM;
		}
		if (vfs_iskernelmount(mp)) {
			error = (strlcpy(path, CAST_DOWN(char *, data), MAXPATHLEN) < MAXPATHLEN)
			    ? 0 : ENAMETOOLONG;
		} else {
			error = copyinstr(data, path, MAXPATHLEN, &len);
		}
		if (error == 0) {
			error = vnode_lookup(path, 0, &vp, ctx);
		}
		if (error == 0 && !vnode_isblk(vp)) {
			error = ENOTBLK;
		}
		if (error != 0) {
			if (vp != NULLVP) {
				vnode_put(vp);
			}
			kfree_data(path, MAXPATHLEN);
			return error;
		}
	}

	error = VNOP_OPEN(vp, open_flags, ctx);
	if (error != 0) {
		if (owns_devvp) {
			vnode_put(vp);
		}
		if (path != NULL) {
			kfree_data(path, MAXPATHLEN);
		}
		return error;
	}

	em = kalloc_type(struct ext2_mount, Z_WAITOK | Z_ZERO | Z_NOFAIL);
	lck_mtx_init(&em->em_lock, &ext2_lck_grp, LCK_ATTR_NULL);
	lck_mtx_init(&em->em_rename_lock, &ext2_lck_grp, LCK_ATTR_NULL);
	lck_mtx_init(&em->em_bcache_lock, &ext2_lck_grp, LCK_ATTR_NULL);
	em->em_mp = mp;
	em->em_devvp = vp;
	em->em_owns_devvp = owns_devvp;
	em->em_hash = kalloc_type(struct ext2_node *, EXT2_HASH_SIZE, Z_WAITOK | Z_ZERO | Z_NOFAIL);
	ext2_bcache_init(em);

	error = ext2_fs_open(&em->em_fs, &ext2_xnu_bio, em, rdonly, &was_dirty);
	if (error != 0) {
		printf("ext2: mount %s failed: error %d\n", path ? path : "dev", error);
		ext2_bcache_destroy(em);
		lck_mtx_destroy(&em->em_bcache_lock, &ext2_lck_grp);
		lck_mtx_destroy(&em->em_rename_lock, &ext2_lck_grp);
		lck_mtx_destroy(&em->em_lock, &ext2_lck_grp);
		kfree_type(struct ext2_node *, EXT2_HASH_SIZE, em->em_hash);
		kfree_type(struct ext2_mount, em);
		(void)VNOP_CLOSE(vp, open_flags, ctx);
		if (owns_devvp) {
			vnode_put(vp);
		}
		if (path != NULL) {
			kfree_data(path, MAXPATHLEN);
		}
		return error;
	}

	if (was_dirty) {
		printf("ext2: warning: %s was not cleanly unmounted; mounting read-write anyway\n",
		    path ? path : "volume");
	}

	vfs_setfsprivate(mp, em);
	vfs_setflags(mp, MNT_LOCAL);
	vfs_setlocklocal(mp);
	vfs_setextendedsecurity(mp);
	vfs_getnewfsid(mp);

	/* Configure UBC / cluster I/O limits to match mtk_ufs.c (512B sectors, 256 KiB max) */
	{
		struct vfsioattr ioattr;
		vfs_ioattr(mp, &ioattr);
		ioattr.io_devblocksize = 512u;
		ioattr.io_maxreadcnt = 256u * 1024u;
		ioattr.io_maxwritecnt = 256u * 1024u;
		ioattr.io_segreadcnt = 32u;
		ioattr.io_segwritecnt = 32u;
		ioattr.io_maxsegreadsize = 256u * 1024u;
		ioattr.io_maxsegwritesize = 256u * 1024u;
		vfs_setioattr(mp, &ioattr);
	}

	{
		struct vfsstatfs *sp = vfs_statfs(mp);
		sp->f_bsize = em->em_fs.block_size;
		sp->f_iosize = PAGE_SIZE;
		sp->f_blocks = em->em_fs.sb.s_blocks_count;
		sp->f_bfree = em->em_fs.sb.s_free_blocks_count;
		sp->f_bavail = (em->em_fs.sb.s_free_blocks_count > em->em_fs.sb.s_r_blocks_count)
		    ? (em->em_fs.sb.s_free_blocks_count - em->em_fs.sb.s_r_blocks_count) : 0;
		sp->f_bused = sp->f_blocks - sp->f_bfree;
		sp->f_files = em->em_fs.sb.s_inodes_count;
		sp->f_ffree = em->em_fs.sb.s_free_inodes_count;
		strlcpy(sp->f_mntfromname, path ? path : "/dev/ufs0s1", sizeof(sp->f_mntfromname));
	}

	lck_mtx_lock(&ext2_mounts_lock);
	em->em_next = ext2_mounts_head;
	ext2_mounts_head = em;
	lck_mtx_unlock(&ext2_mounts_lock);

	if (!rdonly) {
		thread_t th = THREAD_NULL;
		if (kernel_thread_start(ext2_syncer_thread, em, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		} else {
			em->em_syncer_done = true;
		}
	} else {
		em->em_syncer_done = true;
	}

	printf("ext2: mounted %s (%llu MiB, %llu MiB free, %u groups, inode %uB)\n",
	    path ? path : "/dev/ufs0s1",
	    ((uint64_t)em->em_fs.sb.s_blocks_count * em->em_fs.block_size) >> 20,
	    ((uint64_t)em->em_fs.sb.s_free_blocks_count * em->em_fs.block_size) >> 20,
	    em->em_fs.ngroups, em->em_fs.inode_size);

	if (path != NULL) {
		kfree_data(path, MAXPATHLEN);
	}
	return 0;
}

static int
ext2_unmount(mount_t mp, int mntflags, vfs_context_t ctx)
{
	struct ext2_mount *em = EXT2_MP(mp);
	int error;

	/* Stop background syncer first so its vnode_iterate cannot race vflush() */
	lck_mtx_lock(&em->em_lock);
	em->em_syncer_stop = true;
	wakeup(&em->em_syncer_stop);
	while (!em->em_syncer_done) {
		(void)lck_mtx_sleep(&em->em_lock, LCK_SLEEP_DEFAULT,
		    (event_t)&em->em_syncer_done, THREAD_UNINT);
	}
	lck_mtx_unlock(&em->em_lock);

	error = vflush(mp, NULLVP, (mntflags & MNT_FORCE) ? FORCECLOSE : 0);
	if (error != 0) {
		/* Restart syncer if unmount aborted with EBUSY */
		if (!em->em_fs.rdonly) {
			thread_t th = THREAD_NULL;
			lck_mtx_lock(&em->em_lock);
			em->em_syncer_stop = false;
			em->em_syncer_done = false;
			lck_mtx_unlock(&em->em_lock);
			if (kernel_thread_start(ext2_syncer_thread, em, &th) == KERN_SUCCESS) {
				thread_deallocate(th);
			} else {
				lck_mtx_lock(&em->em_lock);
				em->em_syncer_done = true;
				lck_mtx_unlock(&em->em_lock);
			}
		}
		return error;
	}

	lck_mtx_lock(&ext2_mounts_lock);
	for (struct ext2_mount **pp = &ext2_mounts_head; *pp != NULL; pp = &(*pp)->em_next) {
		if (*pp == em) {
			*pp = em->em_next;
			break;
		}
	}
	lck_mtx_unlock(&ext2_mounts_lock);

	lck_mtx_lock(&em->em_lock);
	(void)ext2_fs_close(&em->em_fs);
	lck_mtx_unlock(&em->em_lock);

	vfs_setfsprivate(mp, NULL);
	if (em->em_devvp != NULLVP) {
		int open_flags = em->em_fs.rdonly ? FREAD : (FREAD | FWRITE);
		(void)VNOP_CLOSE(em->em_devvp, open_flags, ctx);
		if (em->em_owns_devvp) {
			vnode_put(em->em_devvp);
		}
	}

	ext2_bcache_destroy(em);
	lck_mtx_destroy(&em->em_bcache_lock, &ext2_lck_grp);
	lck_mtx_destroy(&em->em_rename_lock, &ext2_lck_grp);
	lck_mtx_destroy(&em->em_lock, &ext2_lck_grp);
	kfree_type(struct ext2_node *, EXT2_HASH_SIZE, em->em_hash);
	kfree_type(struct ext2_mount, em);
	return 0;
}

static int
ext2_root(mount_t mp, vnode_t *vpp, __unused vfs_context_t ctx)
{
	return ext2_vget_internal(EXT2_MP(mp), EXT2_ROOT_INO, NULLVP, NULL, EXT2_ROOT_INO, vpp);
}

static int
ext2_vfs_vget(mount_t mp, ino64_t ino, vnode_t *vpp, __unused vfs_context_t ctx)
{
	return ext2_vget_internal(EXT2_MP(mp), (uint32_t)ino, NULLVP, NULL, 0, vpp);
}

static int
ext2_vfs_getattr(mount_t mp, struct vfs_attr *fsap, __unused vfs_context_t ctx)
{
	struct ext2_mount *em = EXT2_MP(mp);
	uint64_t blocks, bfree, bavail, files, ffree, objcount, dircount = 0;

	lck_mtx_lock(&em->em_lock);
	blocks = em->em_fs.sb.s_blocks_count;
	bfree = em->em_fs.sb.s_free_blocks_count;
	bavail = (bfree > em->em_fs.sb.s_r_blocks_count) ? (bfree - em->em_fs.sb.s_r_blocks_count) : 0;
	files = em->em_fs.sb.s_inodes_count;
	ffree = em->em_fs.sb.s_free_inodes_count;
	objcount = files - ffree;
	for (uint32_t g = 0; g < em->em_fs.ngroups; g++) {
		dircount += em->em_fs.groups[g].bg_used_dirs_count;
	}
	lck_mtx_unlock(&em->em_lock);

	VFSATTR_RETURN(fsap, f_objcount, objcount);
	VFSATTR_RETURN(fsap, f_bsize, em->em_fs.block_size);
	VFSATTR_RETURN(fsap, f_iosize, PAGE_SIZE);
	VFSATTR_RETURN(fsap, f_blocks, blocks);
	VFSATTR_RETURN(fsap, f_bfree, bfree);
	VFSATTR_RETURN(fsap, f_bavail, bavail);
	VFSATTR_RETURN(fsap, f_bused, blocks - bfree);
	VFSATTR_RETURN(fsap, f_files, files);
	VFSATTR_RETURN(fsap, f_ffree, ffree);

	if (VFSATTR_IS_ACTIVE(fsap, f_capabilities)) {
		vol_capabilities_attr_t *cap = &fsap->f_capabilities;
		bzero(cap, sizeof(*cap));
		cap->capabilities[VOL_CAPABILITIES_FORMAT] =
		    VOL_CAP_FMT_PERSISTENTOBJECTIDS |
		    VOL_CAP_FMT_SYMBOLICLINKS |
		    VOL_CAP_FMT_HARDLINKS |
		    VOL_CAP_FMT_SPARSE_FILES |
		    VOL_CAP_FMT_CASE_SENSITIVE |
		    VOL_CAP_FMT_CASE_PRESERVING |
		    VOL_CAP_FMT_FAST_STATFS |
		    VOL_CAP_FMT_2TB_FILESIZE |
		    VOL_CAP_FMT_HIDDEN_FILES |
		    VOL_CAP_FMT_PATH_FROM_ID;
		cap->capabilities[VOL_CAPABILITIES_INTERFACES] =
		    VOL_CAP_INT_ADVLOCK |
		    VOL_CAP_INT_FLOCK |
		    VOL_CAP_INT_EXTENDED_SECURITY |
		    VOL_CAP_INT_EXTENDED_ATTR;
		cap->valid[VOL_CAPABILITIES_FORMAT] =
		    VOL_CAP_FMT_PERSISTENTOBJECTIDS |
		    VOL_CAP_FMT_SYMBOLICLINKS |
		    VOL_CAP_FMT_HARDLINKS |
		    VOL_CAP_FMT_JOURNAL |
		    VOL_CAP_FMT_JOURNAL_ACTIVE |
		    VOL_CAP_FMT_NO_ROOT_TIMES |
		    VOL_CAP_FMT_SPARSE_FILES |
		    VOL_CAP_FMT_ZERO_RUNS |
		    VOL_CAP_FMT_CASE_SENSITIVE |
		    VOL_CAP_FMT_CASE_PRESERVING |
		    VOL_CAP_FMT_FAST_STATFS |
		    VOL_CAP_FMT_2TB_FILESIZE |
		    VOL_CAP_FMT_OPENDENYMODES |
		    VOL_CAP_FMT_HIDDEN_FILES |
		    VOL_CAP_FMT_PATH_FROM_ID;
		cap->valid[VOL_CAPABILITIES_INTERFACES] =
		    VOL_CAP_INT_SEARCHFS |
		    VOL_CAP_INT_ATTRLIST |
		    VOL_CAP_INT_NFSEXPORT |
		    VOL_CAP_INT_READDIRATTR |
		    VOL_CAP_INT_EXCHANGEDATA |
		    VOL_CAP_INT_COPYFILE |
		    VOL_CAP_INT_ALLOCATE |
		    VOL_CAP_INT_VOL_RENAME |
		    VOL_CAP_INT_ADVLOCK |
		    VOL_CAP_INT_FLOCK |
		    VOL_CAP_INT_EXTENDED_SECURITY |
		    VOL_CAP_INT_USERACCESS |
		    VOL_CAP_INT_MANLOCK |
		    VOL_CAP_INT_EXTENDED_ATTR |
		    VOL_CAP_INT_NAMEDSTREAMS;
		VFSATTR_SET_SUPPORTED(fsap, f_capabilities);
	}

	VFSATTR_RETURN(fsap, f_filecount, (objcount > dircount) ? (objcount - dircount) : 0);
	VFSATTR_RETURN(fsap, f_dircount, dircount);
	VFSATTR_RETURN(fsap, f_maxobjcount, files);
	VFSATTR_RETURN(fsap, f_owner, 0);
	VFSATTR_RETURN(fsap, f_fssubtype, 0);
	VFSATTR_RETURN(fsap, f_signature, 0x4532);      /* 'E2' */
	VFSATTR_RETURN(fsap, f_carbon_fsid, 0);
	VFSATTR_RETURN(fsap, f_quota, 0);
	VFSATTR_RETURN(fsap, f_reserved, 0);

	if (VFSATTR_IS_ACTIVE(fsap, f_fsid)) {
		fsap->f_fsid = vfs_statfs(mp)->f_fsid;
		VFSATTR_SET_SUPPORTED(fsap, f_fsid);
	}
	if (VFSATTR_IS_ACTIVE(fsap, f_create_time) || VFSATTR_IS_ACTIVE(fsap, f_modify_time) ||
	    VFSATTR_IS_ACTIVE(fsap, f_access_time) || VFSATTR_IS_ACTIVE(fsap, f_backup_time)) {
		struct timespec ts = { .tv_sec = em->em_fs.sb.s_wtime, .tv_nsec = 0 };
		VFSATTR_RETURN(fsap, f_create_time, ts);
		VFSATTR_RETURN(fsap, f_modify_time, ts);
		VFSATTR_RETURN(fsap, f_access_time, ts);
		ts.tv_sec = 0;
		VFSATTR_RETURN(fsap, f_backup_time, ts);
	}
	if (VFSATTR_IS_ACTIVE(fsap, f_uuid)) {
		memcpy(fsap->f_uuid, em->em_fs.sb.s_uuid, sizeof(uuid_t));
		VFSATTR_SET_SUPPORTED(fsap, f_uuid);
	}
	if (VFSATTR_IS_ACTIVE(fsap, f_attributes)) {
		vol_attributes_attr_t *attr = &fsap->f_attributes;
		attr->validattr.commonattr = ATTR_CMN_VALIDMASK;
		attr->validattr.volattr = ATTR_VOL_VALIDMASK;
		attr->validattr.dirattr = ATTR_DIR_VALIDMASK;
		attr->validattr.fileattr = ATTR_FILE_VALIDMASK;
		attr->validattr.forkattr = 0;
		attr->nativeattr = attr->validattr;
		VFSATTR_SET_SUPPORTED(fsap, f_attributes);
	}
	if (VFSATTR_IS_ACTIVE(fsap, f_vol_name)) {
		char vname[17];
		memcpy(vname, em->em_fs.sb.s_volume_name, 16);
		vname[16] = '\0';
		strlcpy(fsap->f_vol_name, vname[0] ? vname : "hakios-var", MAXPATHLEN);
		VFSATTR_SET_SUPPORTED(fsap, f_vol_name);
	}
	return 0;
}

static int
ext2_sync(mount_t mp, __unused int waitfor, __unused vfs_context_t ctx)
{
	struct ext2_mount *em = EXT2_MP(mp);
	em->em_stat_vfs_syncs++;
	return ext2_sync_mount(em, false);
}

static int
sysctl_hakios_ext2 SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char line[256];
	uint64_t hits = 0, misses = 0, bread = 0, bwrite = 0, dsync = 0, sruns = 0, vsync = 0, fsyncs = 0, lookups = 0;

	lck_mtx_lock(&ext2_mounts_lock);
	struct ext2_mount *em = ext2_mounts_head;
	if (em != NULL) {
		hits    = em->em_stat_hits;
		misses  = em->em_stat_misses;
		bread   = em->em_stat_bio_reads;
		bwrite  = em->em_stat_bio_writes;
		dsync   = em->em_stat_dev_syncs;
		sruns   = em->em_stat_syncer_runs;
		vsync   = em->em_stat_vfs_syncs;
		fsyncs  = em->em_stat_fsyncs;
		lookups = em->em_stat_lookups;
	}
	lck_mtx_unlock(&ext2_mounts_lock);

	snprintf(line, sizeof(line),
	    "ext2: bcache %llu hits / %llu misses, bio %llu r / %llu w, dev_syncs %llu, syncer %llu, vfs_sync %llu, fsync %llu, lookups %llu",
	    hits, misses, bread, bwrite, dsync, sruns, vsync, fsyncs, lookups);
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, hakios_ext2, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_hakios_ext2, "A", "ext2 metadata cache and sync counters");

static int
ext2_init(__unused struct vfsconf *vfsc)
{
	return 0;
}

struct vfsops ext2_vfsops = {
	.vfs_mount   = ext2_mount,
	.vfs_unmount = ext2_unmount,
	.vfs_root    = ext2_root,
	.vfs_vget    = ext2_vfs_vget,
	.vfs_getattr = ext2_vfs_getattr,
	.vfs_sync    = ext2_sync,
	.vfs_init    = ext2_init,
};
