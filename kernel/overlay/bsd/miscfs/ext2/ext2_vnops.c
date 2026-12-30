/*
 * XNU VNOP implementation for the ext2 read-write filesystem.
 * File data I/O uses XNU UBC cluster_* (page cache + mmap coherence + VM eviction);
 * metadata mutations go synchronously through ext2_core.c under em_lock.
 */

#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <os/atomic_private.h>
#include <sys/attr.h>
#include <sys/buf.h>
#include <sys/dirent.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/lockf.h>
#include <sys/mount_internal.h>
#include <sys/namei.h>
#include <sys/proc.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <sys/time.h>
#include <sys/ubc.h>
#include <sys/uio.h>
#include <sys/unistd.h>
#include <sys/vnode_internal.h>
#include <sys/xattr.h>
#include <vfs/vfs_support.h>
#include "ext2_fs.h"

#define EXT2_LINK_MAX           32000u

int (**ext2_vnodeop_p)(void *);

/* ---- BSD st_flags <-> ext2 i_flags + optional hakios.bsdflags xattr ---- */

static uint32_t
ext2_get_bsdflags_locked(struct ext2_node *node)
{
	uint32_t flags = 0;

	if (node->en_inode.i_flags & EXT2_IMMUTABLE_FL) flags |= UF_IMMUTABLE;
	if (node->en_inode.i_flags & EXT2_APPEND_FL)    flags |= UF_APPEND;
	if (node->en_inode.i_flags & EXT2_NODUMP_FL)    flags |= UF_NODUMP;

	if (!node->en_bsdflags_loaded) {
		node->en_bsdflags_loaded = true;
		node->en_bsdflags = 0;
		if (node->en_inode.i_file_acl != 0) {
			uint32_t extra = 0;
			size_t got = 0;
			if (ext2_xattr_get(&node->en_mount->em_fs, &node->en_inode,
			    EXT2_XATTR_BSDFLAGS, &extra, sizeof(extra), &got) == 0 && got == sizeof(extra)) {
				node->en_bsdflags = extra;
			}
		}
	}
	return flags | node->en_bsdflags;
}

static int
ext2_set_bsdflags_locked(struct ext2_node *node, uint32_t flags)
{
	uint32_t extra = flags & ~(uint32_t)(UF_IMMUTABLE | UF_APPEND | UF_NODUMP);
	int err = 0;

	node->en_inode.i_flags &= ~(uint32_t)(EXT2_IMMUTABLE_FL | EXT2_APPEND_FL | EXT2_NODUMP_FL);
	if (flags & UF_IMMUTABLE) node->en_inode.i_flags |= EXT2_IMMUTABLE_FL;
	if (flags & UF_APPEND)    node->en_inode.i_flags |= EXT2_APPEND_FL;
	if (flags & UF_NODUMP)    node->en_inode.i_flags |= EXT2_NODUMP_FL;

	node->en_bsdflags_loaded = true;
	node->en_bsdflags = extra;
	if (extra != 0) {
		err = ext2_xattr_set(&node->en_mount->em_fs, node->en_ino, &node->en_inode,
		    EXT2_XATTR_BSDFLAGS, &extra, sizeof(extra), 0);
	} else if (node->en_inode.i_file_acl != 0) {
		err = ext2_xattr_remove(&node->en_mount->em_fs, node->en_ino, &node->en_inode,
		    EXT2_XATTR_BSDFLAGS);
		if (err == ENOATTR) {
			err = 0;
		}
	}
	return err;
}

static void
ext2_init_inode_fields(struct ext2_inode *in, enum vtype vt, struct vnode_attr *vap, vfs_context_t ctx)
{
	uint32_t now = ext2_now_sec();
	kauth_cred_t cred = vfs_context_ucred(ctx);
	uid_t uid = kauth_cred_getuid(cred);
	gid_t gid = kauth_cred_getgid(cred);
	uint16_t perms = 0644u;

	if (vap != NULL) {
		if (VATTR_IS_ACTIVE(vap, va_uid)) {
			uid = vap->va_uid;
			VATTR_SET_SUPPORTED(vap, va_uid);
		}
		if (VATTR_IS_ACTIVE(vap, va_gid)) {
			gid = vap->va_gid;
			VATTR_SET_SUPPORTED(vap, va_gid);
		}
		if (VATTR_IS_ACTIVE(vap, va_mode)) {
			perms = vap->va_mode & ALLPERMS;
			VATTR_SET_SUPPORTED(vap, va_mode);
		}
	}

	bzero(in, sizeof(*in));
	in->i_mode = ext2_vtype_to_ifmt(vt) | perms;
	ext2_inode_set_uid(in, uid);
	ext2_inode_set_gid(in, gid);
	in->i_links_count = (vt == VDIR) ? 2u : 1u;
	in->i_atime = in->i_ctime = in->i_mtime = in->i_crtime = now;
	in->i_extra_isize = 28u;
}

/* ---- Lookup, Create, Mkdir, Mknod, Symlink ---- */

static int
ext2_lookup(struct vnop_lookup_args *ap)
{
	vnode_t dvp = ap->a_dvp;
	struct componentname *cnp = ap->a_cnp;
	struct ext2_node *dnode = EXT2_NODE(dvp);
	struct ext2_mount *em = dnode->en_mount;
	uint32_t child_ino = 0;
	int error;

	*ap->a_vpp = NULLVP;
	if (dnode->en_type != VDIR) {
		return ENOTDIR;
	}
	if (cnp->cn_namelen == 1 && cnp->cn_nameptr[0] == '.') {
		error = vnode_get(dvp);
		if (error == 0) {
			*ap->a_vpp = dvp;
		}
		return error;
	}

	lck_mtx_lock(&em->em_lock);
	em->em_stat_lookups++;
	error = ext2_dir_lookup(&em->em_fs, &dnode->en_inode, cnp->cn_nameptr, (size_t)cnp->cn_namelen,
	    &child_ino, NULL);
	lck_mtx_unlock(&em->em_lock);

	if (error == ENOENT) {
		if ((cnp->cn_nameiop == CREATE || cnp->cn_nameiop == RENAME) && (cnp->cn_flags & ISLASTCN)) {
			return EJUSTRETURN;
		}
		return ENOENT;
	}
	if (error != 0) {
		return error;
	}
	if (child_ino == dnode->en_ino) {
		error = vnode_get(dvp);
		if (error == 0) {
			*ap->a_vpp = dvp;
		}
		return error;
	}
	/* Never attach child dvp as v_parent / en_parent_ino when traversing '..' (ISDOTDOT) */
	if (cnp->cn_flags & ISDOTDOT) {
		return ext2_vget_internal(em, child_ino, NULLVP, NULL, 0, ap->a_vpp);
	}
	return ext2_vget_internal(em, child_ino, dvp, cnp, dnode->en_ino, ap->a_vpp);
}

static int
ext2_make_child(vnode_t dvp, struct componentname *cnp, struct vnode_attr *vap,
    enum vtype vt, const char *sym_target, vnode_t *vpp, vfs_context_t ctx)
{
	struct ext2_node *dnode = EXT2_NODE(dvp);
	struct ext2_mount *em = dnode->en_mount;
	uint32_t child_ino = 0;
	struct ext2_inode child_in;
	uint32_t now = ext2_now_sec();
	int error;

	*vpp = NULLVP;
	if (cnp->cn_namelen == 0 || cnp->cn_namelen > EXT2_NAME_LEN) {
		return ENAMETOOLONG;
	}

	lck_mtx_lock(&em->em_lock);
	if (dnode->en_inode.i_links_count == 0) {
		lck_mtx_unlock(&em->em_lock);
		return ENOENT;
	}
	if (vt == VDIR && dnode->en_inode.i_links_count >= EXT2_LINK_MAX) {
		lck_mtx_unlock(&em->em_lock);
		return EMLINK;
	}
	if (ext2_dir_lookup(&em->em_fs, &dnode->en_inode, cnp->cn_nameptr, (size_t)cnp->cn_namelen,
	    &child_ino, NULL) == 0) {
		lck_mtx_unlock(&em->em_lock);
		return EEXIST;
	}
	error = ext2_inode_alloc(&em->em_fs, dnode->en_ino, (vt == VDIR), &child_ino);
	if (error != 0) {
		lck_mtx_unlock(&em->em_lock);
		return error;
	}
	ext2_init_inode_fields(&child_in, vt, vap, ctx);
	if (vt == VDIR) {
		error = ext2_dir_add(&em->em_fs, child_ino, &child_in, ".", 1, child_ino, EXT2_FT_DIR);
		if (error == 0) {
			error = ext2_dir_add(&em->em_fs, child_ino, &child_in, "..", 2, dnode->en_ino, EXT2_FT_DIR);
		}
	} else if (vt == VLNK && sym_target != NULL) {
		size_t tlen = strlen(sym_target);
		if (tlen > 4095) {
			error = ENAMETOOLONG;
		} else if (tlen < sizeof(child_in.i_block)) {
			/* Standard Linux ext2 fast symlink (<60 bytes, NUL-terminated in i_block[]) */
			memcpy(child_in.i_block, sym_target, tlen);
			ext2_inode_set_size(&child_in, tlen);
		} else {
			uint32_t pblk = 0;
			error = ext2_bmap(&em->em_fs, child_ino, &child_in, 0, true, &pblk, NULL);
			if (error == 0) {
				uint8_t *blk = em->em_fs.scratch[4];
				memset(blk, 0, 4096);
				memcpy(blk, sym_target, tlen);
				error = em->em_fs.bio.write_blk(em->em_fs.bio_ctx, pblk, blk, true);
				if (error == 0) {
					ext2_inode_set_size(&child_in, tlen);
				}
			}
		}
	}
	if (error == 0) {
		error = ext2_inode_write(&em->em_fs, child_ino, &child_in);
	}
	if (error == 0) {
		error = ext2_dir_add(&em->em_fs, dnode->en_ino, &dnode->en_inode,
		    cnp->cn_nameptr, (size_t)cnp->cn_namelen, child_ino, ext2_vtype_to_ft(vt));
	}
	if (error == 0) {
		if (vt == VDIR) {
			dnode->en_inode.i_links_count++;
		}
		dnode->en_inode.i_mtime = dnode->en_inode.i_ctime = now;
		error = ext2_inode_write(&em->em_fs, dnode->en_ino, &dnode->en_inode);
	} else {
		if (!ext2_is_fast_symlink(&em->em_fs, &child_in)) {
			(void)ext2_truncate_blocks(&em->em_fs, child_ino, &child_in, 0);
		}
		(void)ext2_inode_free(&em->em_fs, child_ino, (vt == VDIR));
	}
	lck_mtx_unlock(&em->em_lock);

	if (error != 0) {
		return error;
	}
	return ext2_vget_internal(em, child_ino, dvp, cnp, dnode->en_ino, vpp);
}

static int
ext2_create(struct vnop_create_args *ap)
{
	return ext2_make_child(ap->a_dvp, ap->a_cnp, ap->a_vap, VREG, NULL, ap->a_vpp, ap->a_context);
}

static int
ext2_mknod(struct vnop_mknod_args *ap)
{
	enum vtype vt = (ap->a_vap && VATTR_IS_ACTIVE(ap->a_vap, va_type)) ? ap->a_vap->va_type : VREG;
	if (vt != VSOCK && vt != VFIFO && vt != VREG) {
		return ENOTSUP;
	}
	return ext2_make_child(ap->a_dvp, ap->a_cnp, ap->a_vap, vt, NULL, ap->a_vpp, ap->a_context);
}

static int
ext2_mkdir(struct vnop_mkdir_args *ap)
{
	return ext2_make_child(ap->a_dvp, ap->a_cnp, ap->a_vap, VDIR, NULL, ap->a_vpp, ap->a_context);
}

static int
ext2_symlink(struct vnop_symlink_args *ap)
{
	return ext2_make_child(ap->a_dvp, ap->a_cnp, ap->a_vap, VLNK, ap->a_target, ap->a_vpp, ap->a_context);
}

static int
ext2_open(__unused struct vnop_open_args *ap)
{
	return 0;
}

static int
ext2_close(__unused struct vnop_close_args *ap)
{
	return 0;
}

static int
ext2_access(__unused struct vnop_access_args *ap)
{
	return 0;
}

/* ---- Getattr & Setattr ---- */

static int
ext2_getattr(struct vnop_getattr_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct vnode_attr *vap = ap->a_vap;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	struct timespec ts;

	lck_mtx_lock(&em->em_lock);
	uint64_t size = ext2_inode_size(&node->en_inode);
	uint64_t alloc = (uint64_t)node->en_inode.i_blocks * 512ULL;

	VATTR_RETURN(vap, va_rdev, 0);
	VATTR_RETURN(vap, va_nlink, node->en_inode.i_links_count);
	VATTR_RETURN(vap, va_total_size, size);
	VATTR_RETURN(vap, va_total_alloc, alloc);
	VATTR_RETURN(vap, va_data_size, size);
	VATTR_RETURN(vap, va_data_alloc, alloc);
	VATTR_RETURN(vap, va_iosize, PAGE_SIZE);
	VATTR_RETURN(vap, va_uid, ext2_inode_uid(&node->en_inode));
	VATTR_RETURN(vap, va_gid, ext2_inode_gid(&node->en_inode));
	VATTR_RETURN(vap, va_mode, node->en_inode.i_mode & ALLPERMS);
	if (VATTR_IS_ACTIVE(vap, va_flags)) {
		VATTR_RETURN(vap, va_flags, ext2_get_bsdflags_locked(node));
	}
	ts.tv_nsec = 0;
	ts.tv_sec = node->en_inode.i_crtime ? node->en_inode.i_crtime : node->en_inode.i_ctime;
	VATTR_RETURN(vap, va_create_time, ts);
	ts.tv_sec = node->en_inode.i_atime;
	VATTR_RETURN(vap, va_access_time, ts);
	ts.tv_sec = node->en_inode.i_mtime;
	VATTR_RETURN(vap, va_modify_time, ts);
	ts.tv_sec = node->en_inode.i_ctime;
	VATTR_RETURN(vap, va_change_time, ts);
	VATTR_RETURN(vap, va_fileid, node->en_ino);
	VATTR_RETURN(vap, va_linkid, node->en_ino);
	VATTR_RETURN(vap, va_fsid, vfs_statfs(vnode_mount(vp))->f_fsid.val[0]);
	VATTR_RETURN(vap, va_filerev, 0);
	VATTR_RETURN(vap, va_gen, node->en_inode.i_generation);

	if (VATTR_IS_ACTIVE(vap, va_parentid) || VATTR_IS_ACTIVE(vap, va_name)) {
		uint32_t pino = node->en_parent_ino;
		if (node->en_ino == EXT2_ROOT_INO) {
			pino = EXT2_ROOT_INO;
		} else if (pino == 0 && node->en_type == VDIR) {
			(void)ext2_dir_lookup(&em->em_fs, &node->en_inode, "..", 2, &pino, NULL);
			node->en_parent_ino = pino;
		}
		if (pino != 0) {
			VATTR_RETURN(vap, va_parentid, pino);
			if (VATTR_IS_ACTIVE(vap, va_name) && vap->va_name != NULL && node->en_ino != EXT2_ROOT_INO) {
				struct ext2_inode pin;
				if (ext2_inode_read(&em->em_fs, pino, &pin) == 0 &&
				    ext2_dir_find_name(&em->em_fs, &pin, node->en_ino, vap->va_name, MAXPATHLEN) == 0) {
					VATTR_SET_SUPPORTED(vap, va_name);
				}
			}
		}
	}
	lck_mtx_unlock(&em->em_lock);
	return 0;
}

static int
ext2_setattr(struct vnop_setattr_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct vnode_attr *vap = ap->a_vap;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	bool resized = false;
	uint64_t new_size = 0, old_size = 0;
	int error = 0;

	if (VATTR_IS_ACTIVE(vap, va_data_size)) {
		if (node->en_type == VDIR) {
			return EISDIR;
		}
		if (node->en_type != VREG) {
			return EINVAL;
		}
		lck_rw_lock_exclusive(&node->en_io_lock);
		new_size = vap->va_data_size;
		lck_mtx_lock(&em->em_lock);
		old_size = ext2_inode_size(&node->en_inode);
		lck_mtx_unlock(&em->em_lock);

		if (new_size < old_size) {
			/* Push dirty pages, clamp inode size before ubc_setsize so concurrent pageout never writes past new_size */
			(void)cluster_push(vp, IO_SYNC);
			lck_mtx_lock(&em->em_lock);
			ext2_inode_set_size(&node->en_inode, new_size);
			lck_mtx_unlock(&em->em_lock);
			(void)ubc_setsize(vp, (off_t)new_size);
			lck_mtx_lock(&em->em_lock);
			/* Restore old_size momentarily inside em_lock so ext2_truncate_blocks zeros partial tail block */
			ext2_inode_set_size(&node->en_inode, old_size);
			error = ext2_truncate_blocks(&em->em_fs, node->en_ino, &node->en_inode, new_size);
			lck_mtx_unlock(&em->em_lock);
		} else if (new_size > old_size) {
			lck_mtx_lock(&em->em_lock);
			ext2_inode_set_size(&node->en_inode, new_size);
			node->en_dirty = true;
			lck_mtx_unlock(&em->em_lock);
			(void)ubc_setsize(vp, (off_t)new_size);
		}
		lck_rw_unlock_exclusive(&node->en_io_lock);
		if (error != 0) {
			return error;
		}
		resized = true;
		VATTR_SET_SUPPORTED(vap, va_data_size);
	}

	lck_mtx_lock(&em->em_lock);
	if (VATTR_IS_ACTIVE(vap, va_mode)) {
		node->en_inode.i_mode = (node->en_inode.i_mode & EXT2_S_IFMT) | (vap->va_mode & ALLPERMS);
		VATTR_SET_SUPPORTED(vap, va_mode);
	}
	if (VATTR_IS_ACTIVE(vap, va_uid)) {
		ext2_inode_set_uid(&node->en_inode, vap->va_uid);
		VATTR_SET_SUPPORTED(vap, va_uid);
	}
	if (VATTR_IS_ACTIVE(vap, va_gid)) {
		ext2_inode_set_gid(&node->en_inode, vap->va_gid);
		VATTR_SET_SUPPORTED(vap, va_gid);
	}
	if (VATTR_IS_ACTIVE(vap, va_flags)) {
		error = ext2_set_bsdflags_locked(node, vap->va_flags);
		if (error == 0) {
			VATTR_SET_SUPPORTED(vap, va_flags);
		}
	}
	if (VATTR_IS_ACTIVE(vap, va_create_time)) {
		node->en_inode.i_crtime = (uint32_t)vap->va_create_time.tv_sec;
		VATTR_SET_SUPPORTED(vap, va_create_time);
	}
	if (VATTR_IS_ACTIVE(vap, va_access_time)) {
		node->en_inode.i_atime = (uint32_t)vap->va_access_time.tv_sec;
		VATTR_SET_SUPPORTED(vap, va_access_time);
	}
	if (VATTR_IS_ACTIVE(vap, va_modify_time)) {
		node->en_inode.i_mtime = (uint32_t)vap->va_modify_time.tv_sec;
		VATTR_SET_SUPPORTED(vap, va_modify_time);
	}
	if (VATTR_IS_ACTIVE(vap, va_change_time)) {
		node->en_inode.i_ctime = (uint32_t)vap->va_change_time.tv_sec;
		VATTR_SET_SUPPORTED(vap, va_change_time);
	} else {
		node->en_inode.i_ctime = ext2_now_sec();
		if (resized) {
			node->en_inode.i_mtime = node->en_inode.i_ctime;
		}
	}
	if (error == 0) {
		error = ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
		node->en_dirty = false;
	}
	lck_mtx_unlock(&em->em_lock);
	return error;
}

/* ---- UBC Data I/O (read, write, blockmap, strategy, pagein, pageout, fsync) ---- */

static int
ext2_read(struct vnop_read_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct uio *uio = ap->a_uio;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	off_t filesize;
	int error;

	if (node->en_type == VDIR) {
		return EISDIR;
	}
	if (node->en_type != VREG || uio_offset(uio) < 0) {
		return EINVAL;
	}
	if (uio_resid(uio) == 0) {
		return 0;
	}
	lck_rw_lock_shared(&node->en_io_lock);
	lck_mtx_lock(&em->em_lock);
	filesize = (off_t)ext2_inode_size(&node->en_inode);
	lck_mtx_unlock(&em->em_lock);
	error = cluster_read(vp, uio, filesize, ap->a_ioflag);
	lck_rw_unlock_shared(&node->en_io_lock);
	return error;
}

static int
ext2_write(struct vnop_write_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct uio *uio = ap->a_uio;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	off_t orig_size, planned_size, actual_size, write_end;
	int error;

	if (node->en_type == VDIR) {
		return EISDIR;
	}
	if (node->en_type != VREG || uio_offset(uio) < 0) {
		return EINVAL;
	}
	if (uio_resid(uio) == 0) {
		return 0;
	}

	lck_rw_lock_exclusive(&node->en_io_lock);
	lck_mtx_lock(&em->em_lock);
	orig_size = (off_t)ext2_inode_size(&node->en_inode);
	if (ap->a_ioflag & IO_APPEND) {
		uio_setoffset(uio, orig_size);
	}
	write_end = uio_offset(uio) + uio_resid(uio);
	planned_size = (write_end > orig_size) ? write_end : orig_size;
	/* Advance in-memory inode size BEFORE cluster_write so concurrent/nested pageout never sees stale orig_size */
	if (planned_size > orig_size) {
		ext2_inode_set_size(&node->en_inode, (uint64_t)planned_size);
	}
	lck_mtx_unlock(&em->em_lock);

	if (planned_size > orig_size) {
		(void)ubc_setsize(vp, planned_size);
	}

	int ioflags = ap->a_ioflag;
	if (uio_offset(uio) > orig_size) {
		ioflags |= IO_HEADZEROFILL;
	}
	error = cluster_write(vp, uio, orig_size, planned_size, orig_size, planned_size, ioflags);

	actual_size = (uio_offset(uio) > orig_size) ? uio_offset(uio) : orig_size;
	if (actual_size != planned_size) {
		/* Roll back UBC size on short/failed extending write */
		(void)ubc_setsize(vp, actual_size);
	}

	lck_mtx_lock(&em->em_lock);
	ext2_inode_set_size(&node->en_inode, (uint64_t)actual_size);
	node->en_inode.i_mtime = node->en_inode.i_ctime = ext2_now_sec();
	node->en_dirty = true;
	if (ap->a_ioflag & IO_SYNC) {
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
		node->en_dirty = false;
	}
	lck_mtx_unlock(&em->em_lock);

	lck_rw_unlock_exclusive(&node->en_io_lock);
	return error;
}

static int
ext2_blockmap(struct vnop_blockmap_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	uint64_t foff = (uint64_t)ap->a_foffset;
	uint32_t lblk = (uint32_t)(foff / 4096u);
	uint32_t intra = (uint32_t)(foff % 4096u);
	bool is_write = (ap->a_flags & VNODE_WRITE) != 0;
	uint32_t max_blks = (uint32_t)((intra + ap->a_size + 4095u) / 4096u);
	uint32_t pblk = 0, run = 1u;
	bool idirty = false;
	int error;

	if (ap->a_bpn == NULL) {
		return 0;
	}
	if (max_blks == 0) {
		max_blks = 1u;
	} else if (max_blks > 64u) {
		max_blks = 64u;
	}
	lck_mtx_lock(&em->em_lock);
	error = ext2_bmap_ex(&em->em_fs, node->en_ino, &node->en_inode, lblk, max_blks,
	    is_write ? (EXT2_BMAP_ALLOC | EXT2_BMAP_NOZERO_DATA | EXT2_BMAP_DEFER_INODE) : 0u,
	    &pblk, &run, &idirty);
	if (idirty) {
		node->en_dirty = true;
	}
	lck_mtx_unlock(&em->em_lock);
	if (error != 0) {
		return error;
	}

	if (pblk == 0) {
		*ap->a_bpn = (daddr64_t)-1;
		if (ap->a_run != NULL) {
			size_t avail = 4096u - intra;
			*ap->a_run = (ap->a_size < avail) ? ap->a_size : avail;
		}
	} else {
		*ap->a_bpn = (daddr64_t)pblk * 8LL + (daddr64_t)(intra / 512u);
		if (ap->a_run != NULL) {
			size_t avail = (size_t)run * 4096u - intra;
			*ap->a_run = (ap->a_size < avail) ? ap->a_size : avail;
		}
	}
	return 0;
}

static int
ext2_strategy(struct vnop_strategy_args *ap)
{
	buf_t bp = ap->a_bp;
	vnode_t vp = buf_vnode(bp);
	struct ext2_node *node = EXT2_NODE(vp);

	if (node == NULL || node->en_mount == NULL || node->en_mount->em_devvp == NULLVP) {
		buf_seterror(bp, EIO);
		buf_biodone(bp);
		return EIO;
	}
	if (!(buf_flags(bp) & B_READ)) {
		struct ext2_mount *em = node->en_mount;
		daddr64_t blkno = buf_blkno(bp);
		uint32_t cnt = buf_count(bp);
		os_atomic_store(&em->em_dev_dirty, 1u, release);
		if (blkno >= 0 && cnt > 0) {
			uint32_t start_blk = (uint32_t)((uint64_t)blkno / 8ULL);
			uint32_t end_blk = (uint32_t)(((uint64_t)blkno * 512ULL + cnt + 4095ULL) / 4096ULL);
			if (end_blk > start_blk) {
				ext2_bcache_invalidate_range(em, start_blk, end_blk - start_blk);
			}
		}
	}
	return buf_strategy(node->en_mount->em_devvp, ap);
}

static int
ext2_pagein(struct vnop_pagein_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	off_t filesize;

	lck_mtx_lock(&em->em_lock);
	filesize = (off_t)ext2_inode_size(&node->en_inode);
	lck_mtx_unlock(&em->em_lock);
	return cluster_pagein(vp, ap->a_pl, ap->a_pl_offset, ap->a_f_offset,
	    (int)ap->a_size, filesize, ap->a_flags);
}

static int
ext2_pageout(struct vnop_pageout_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	off_t filesize;

	lck_mtx_lock(&em->em_lock);
	filesize = (off_t)ext2_inode_size(&node->en_inode);
	lck_mtx_unlock(&em->em_lock);
	return cluster_pageout(vp, ap->a_pl, ap->a_pl_offset, ap->a_f_offset,
	    (int)ap->a_size, filesize, ap->a_flags);
}

static int
ext2_fsync(struct vnop_fsync_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	bool did_write = false;
	int error = 0;

	if (node->en_type == VREG && vnode_hasdirtyblks(vp)) {
		int push_err = 0;
		lck_rw_lock_shared(&node->en_io_lock);
		/* cluster_push*() returns the number of clusters pushed, NOT an errno */
		int pushed = cluster_push_err(vp, IO_SYNC, NULL, NULL, &push_err);
		lck_rw_unlock_shared(&node->en_io_lock);
		error = push_err;
		if (pushed > 0) {
			did_write = true;
		}
	}
	lck_mtx_lock(&em->em_lock);
	em->em_stat_fsyncs++;
	if (node->en_dirty && node->en_inode.i_dtime == 0) {
		int ierr = ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
		if (error == 0) {
			error = ierr;
		}
		node->en_dirty = false;
		did_write = true;
	}
	if (ap->a_waitfor == MNT_WAIT && (did_write || os_atomic_load(&em->em_dev_dirty, relaxed))) {
		int serr = ext2_fs_sync(&em->em_fs);
		if (error == 0) {
			error = serr;
		}
	}
	lck_mtx_unlock(&em->em_lock);
	return error;
}

static int
ext2_mmap(__unused struct vnop_mmap_args *ap)
{
	return 0;
}

static int
ext2_mnomap(__unused struct vnop_mnomap_args *ap)
{
	return 0;
}

static int
ext2_blktooff(struct vnop_blktooff_args *ap)
{
	*ap->a_offset = (off_t)ap->a_lblkno * 4096LL;
	return 0;
}

static int
ext2_offtoblk(struct vnop_offtoblk_args *ap)
{
	*ap->a_lblkno = (daddr64_t)(ap->a_offset / 4096LL);
	return 0;
}

/* ---- Directory read, symlink read, link, remove, rmdir, rename ---- */

static int
ext2_readdir(struct vnop_readdir_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct uio *uio = ap->a_uio;
	struct ext2_node *dnode = EXT2_NODE(vp);
	struct ext2_mount *em = dnode->en_mount;
	uint8_t *blk;
	uint64_t dsize;
	int numdirent = 0, error = 0;

	if (dnode->en_type != VDIR) {
		return ENOTDIR;
	}
	if (ap->a_flags & (VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF)) {
		return EINVAL;
	}
	if (uio_offset(uio) < 0) {
		return EINVAL;
	}

	blk = kalloc_data(4096, Z_WAITOK);
	if (blk == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&em->em_lock);
	dsize = ext2_inode_size(&dnode->en_inode);
	lck_mtx_unlock(&em->em_lock);

	while (uio_resid(uio) > 0 && (uint64_t)uio_offset(uio) < dsize && error == 0) {
		uint64_t cur = (uint64_t)uio_offset(uio);
		uint32_t lb = (uint32_t)(cur / 4096u);
		uint32_t target_off = (uint32_t)(cur % 4096u);
		uint32_t pblk = 0, off = 0;

		lck_mtx_lock(&em->em_lock);
		error = ext2_bmap(&em->em_fs, dnode->en_ino, &dnode->en_inode, lb, false, &pblk, NULL);
		if (error == 0 && pblk != 0) {
			error = em->em_fs.bio.read_blk(em->em_fs.bio_ctx, pblk, blk);
		}
		lck_mtx_unlock(&em->em_lock);
		if (error != 0) {
			break;
		}
		if (pblk == 0) {
			uio_setoffset(uio, (off_t)(lb + 1u) * 4096LL);
			continue;
		}

		/* Walk from block offset 0 so mid-block resumes after concurrent compaction never land in slack */
		while (off + 8u <= 4096u && uio_resid(uio) > 0) {
			const struct ext2_dir_entry_2 *de = (const struct ext2_dir_entry_2 *)(blk + off);
			if (de->rec_len < 8u || off + de->rec_len > 4096u) {
				off = 4096u;
				break;
			}
			if (off >= target_off && de->inode != 0 && de->name_len > 0) {
				struct dirent dent;
				uint16_t reclen = (uint16_t)((offsetof(struct dirent, d_name) + de->name_len + 1u + 3u) & ~3u);
				if ((size_t)uio_resid(uio) < reclen) {
					uio_setoffset(uio, (off_t)lb * 4096LL + off);
					goto done;
				}
				bzero(&dent, reclen);
				dent.d_ino = de->inode;
				dent.d_reclen = reclen;
				dent.d_namlen = de->name_len;
				switch (de->file_type) {
				case EXT2_FT_REG_FILE: dent.d_type = DT_REG; break;
				case EXT2_FT_DIR:      dent.d_type = DT_DIR; break;
				case EXT2_FT_SYMLINK:  dent.d_type = DT_LNK; break;
				case EXT2_FT_FIFO:     dent.d_type = DT_FIFO; break;
				case EXT2_FT_SOCK:     dent.d_type = DT_SOCK; break;
				case EXT2_FT_CHRDEV:   dent.d_type = DT_CHR; break;
				case EXT2_FT_BLKDEV:   dent.d_type = DT_BLK; break;
				default:               dent.d_type = DT_UNKNOWN; break;
				}
				memcpy(dent.d_name, de->name, de->name_len);
				dent.d_name[de->name_len] = '\0';
				error = uiomove((caddr_t)&dent, reclen, uio);
				if (error != 0) {
					goto done;
				}
				numdirent++;
			}
			off += de->rec_len;
		}
		uio_setoffset(uio, (off_t)lb * 4096LL + off);
	}

done:
	if (ap->a_numdirent != NULL) {
		*ap->a_numdirent = numdirent;
	}
	if (ap->a_eofflag != NULL) {
		*ap->a_eofflag = ((uint64_t)uio_offset(uio) >= dsize) ? 1 : 0;
	}
	kfree_data(blk, 4096);
	return error;
}

static int
ext2_readlink(struct vnop_readlink_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = node->en_mount;
	uint64_t len;
	char *buf;
	int error = 0;

	if (node->en_type != VLNK) {
		return EINVAL;
	}
	buf = kalloc_data(4096, Z_WAITOK);
	if (buf == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&em->em_lock);
	len = ext2_inode_size(&node->en_inode);
	if (len > 4095) {
		len = 4095;
	}
	if (ext2_is_fast_symlink(&em->em_fs, &node->en_inode) && len <= sizeof(node->en_inode.i_block)) {
		memcpy(buf, node->en_inode.i_block, (size_t)len);
	} else {
		uint32_t pblk = 0;
		error = ext2_bmap(&em->em_fs, node->en_ino, &node->en_inode, 0, false, &pblk, NULL);
		if (error == 0 && pblk != 0) {
			error = em->em_fs.bio.read_blk(em->em_fs.bio_ctx, pblk, buf);
		}
	}
	lck_mtx_unlock(&em->em_lock);

	if (error == 0) {
		error = uiomove(buf, (int)len, ap->a_uio);
	}
	kfree_data(buf, 4096);
	return error;
}

static int
ext2_link(struct vnop_link_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_node *dnode = EXT2_NODE(ap->a_tdvp);
	struct ext2_mount *em = dnode->en_mount;
	struct componentname *cnp = ap->a_cnp;
	uint32_t dummy = 0;
	int error;

	if (node->en_type == VDIR) {
		return EPERM;
	}
	if (node->en_mount != em) {
		return EXDEV;
	}
	lck_mtx_lock(&em->em_lock);
	if (dnode->en_inode.i_links_count == 0 || node->en_inode.i_links_count == 0) {
		lck_mtx_unlock(&em->em_lock);
		return ENOENT;
	}
	if (node->en_inode.i_links_count >= EXT2_LINK_MAX) {
		lck_mtx_unlock(&em->em_lock);
		return EMLINK;
	}
	if (ext2_dir_lookup(&em->em_fs, &dnode->en_inode, cnp->cn_nameptr, (size_t)cnp->cn_namelen,
	    &dummy, NULL) == 0) {
		lck_mtx_unlock(&em->em_lock);
		return EEXIST;
	}
	node->en_inode.i_links_count++;
	node->en_inode.i_ctime = ext2_now_sec();
	error = ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
	if (error == 0) {
		error = ext2_dir_add(&em->em_fs, dnode->en_ino, &dnode->en_inode,
		    cnp->cn_nameptr, (size_t)cnp->cn_namelen, node->en_ino, ext2_vtype_to_ft(node->en_type));
		if (error == 0) {
			dnode->en_inode.i_mtime = dnode->en_inode.i_ctime = ext2_now_sec();
			error = ext2_inode_write(&em->em_fs, dnode->en_ino, &dnode->en_inode);
		} else {
			node->en_inode.i_links_count--;
			(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
		}
	}
	lck_mtx_unlock(&em->em_lock);
	return error;
}

static int
ext2_remove(struct vnop_remove_args *ap)
{
	struct ext2_node *dnode = EXT2_NODE(ap->a_dvp);
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = dnode->en_mount;
	struct componentname *cnp = ap->a_cnp;
	uint32_t found = 0;
	int error;

	if (node->en_type == VDIR) {
		return EPERM;
	}
	lck_mtx_lock(&em->em_lock);
	/* Re-verify entry still points to node under em_lock (closes lookup->remove TOCTOU) */
	error = ext2_dir_lookup(&em->em_fs, &dnode->en_inode, cnp->cn_nameptr, (size_t)cnp->cn_namelen, &found, NULL);
	if (error == 0 && found != node->en_ino) {
		error = ENOENT;
	}
	if (error == 0) {
		error = ext2_dir_remove(&em->em_fs, dnode->en_ino, &dnode->en_inode,
		    cnp->cn_nameptr, (size_t)cnp->cn_namelen, NULL);
	}
	if (error == 0) {
		uint32_t now = ext2_now_sec();
		dnode->en_inode.i_mtime = dnode->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, dnode->en_ino, &dnode->en_inode);
		if (node->en_inode.i_links_count > 0) {
			node->en_inode.i_links_count--;
		}
		node->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
	}
	lck_mtx_unlock(&em->em_lock);
	if (error == 0) {
		cache_purge(ap->a_vp);
	}
	return error;
}

static int
ext2_rmdir(struct vnop_rmdir_args *ap)
{
	struct ext2_node *dnode = EXT2_NODE(ap->a_dvp);
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = dnode->en_mount;
	struct componentname *cnp = ap->a_cnp;
	uint32_t found = 0;
	int error;

	if (node->en_ino == EXT2_ROOT_INO || node->en_ino == dnode->en_ino) {
		return EINVAL;
	}
	lck_mtx_lock(&em->em_lock);
	error = ext2_dir_lookup(&em->em_fs, &dnode->en_inode, cnp->cn_nameptr, (size_t)cnp->cn_namelen, &found, NULL);
	if (error == 0 && found != node->en_ino) {
		error = ENOENT;
	}
	if (error == 0) {
		error = ext2_dir_isempty(&em->em_fs, &node->en_inode);
	}
	if (error == 0) {
		error = ext2_dir_remove(&em->em_fs, dnode->en_ino, &dnode->en_inode,
		    cnp->cn_nameptr, (size_t)cnp->cn_namelen, NULL);
	}
	if (error == 0) {
		uint32_t now = ext2_now_sec();
		if (dnode->en_inode.i_links_count > 2) {
			dnode->en_inode.i_links_count--;
		}
		dnode->en_inode.i_mtime = dnode->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, dnode->en_ino, &dnode->en_inode);

		node->en_inode.i_links_count = 0;
		node->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
	}
	lck_mtx_unlock(&em->em_lock);
	if (error == 0) {
		cache_purge(ap->a_vp);
	}
	return error;
}

static int
ext2_rename(struct vnop_rename_args *ap)
{
	vnode_t fdvp = ap->a_fdvp, fvp = ap->a_fvp, tdvp = ap->a_tdvp, tvp = ap->a_tvp;
	struct componentname *fcnp = ap->a_fcnp, *tcnp = ap->a_tcnp;
	struct ext2_node *fd = EXT2_NODE(fdvp), *f = EXT2_NODE(fvp), *td = EXT2_NODE(tdvp);
	struct ext2_node *t = tvp ? EXT2_NODE(tvp) : NULL;
	struct ext2_mount *em = fd->en_mount;
	uint32_t now = ext2_now_sec();
	uint32_t src_ino = 0, dst_ino = 0;
	int error = 0;

	if (f->en_mount != em || td->en_mount != em) {
		return EXDEV;
	}
	if (f == t) {
		return 0;
	}
	if (f->en_ino == EXT2_ROOT_INO) {
		return EINVAL;
	}

	lck_mtx_lock(&em->em_rename_lock);
	lck_mtx_lock(&em->em_lock);

	/* Re-verify destination dir alive and source entry still maps to f (closes TOCTOU) */
	if (td->en_inode.i_links_count == 0) {
		error = ENOENT;
		goto unlock;
	}
	error = ext2_dir_lookup(&em->em_fs, &fd->en_inode, fcnp->cn_nameptr, (size_t)fcnp->cn_namelen, &src_ino, NULL);
	if (error != 0 || src_ino != f->en_ino) {
		error = ENOENT;
		goto unlock;
	}
	if (f->en_type == VDIR && fd != td && t == NULL && td->en_inode.i_links_count >= EXT2_LINK_MAX) {
		error = EMLINK;
		goto unlock;
	}

	/* Prevent moving a directory into its own descendant */
	if (f->en_type == VDIR && fd != td) {
		uint32_t walk = td->en_ino;
		bool reached_root = false;
		for (int depth = 0; depth < 256; depth++) {
			if (walk == f->en_ino) {
				error = EINVAL;
				goto unlock;
			}
			if (walk == EXT2_ROOT_INO) {
				reached_root = true;
				break;
			}
			struct ext2_inode wi;
			if (ext2_inode_read(&em->em_fs, walk, &wi) != 0) {
				error = EIO;
				goto unlock;
			}
			uint32_t parent = EXT2_ROOT_INO;
			if (ext2_dir_lookup(&em->em_fs, &wi, "..", 2, &parent, NULL) != 0 || parent == walk) {
				error = EIO;
				goto unlock;
			}
			walk = parent;
		}
		if (!reached_root) {
			error = ELOOP;
			goto unlock;
		}
	}

	/* Re-verify target entry state under em_lock */
	int dst_err = ext2_dir_lookup(&em->em_fs, &td->en_inode, tcnp->cn_nameptr, (size_t)tcnp->cn_namelen, &dst_ino, NULL);
	if (t != NULL) {
		if (dst_err != 0 || dst_ino != t->en_ino) {
			error = ENOENT;
			goto unlock;
		}
		if (f->en_type == VDIR && t->en_type != VDIR) {
			error = ENOTDIR;
			goto unlock;
		}
		if (f->en_type != VDIR && t->en_type == VDIR) {
			error = EISDIR;
			goto unlock;
		}
		if (t->en_type == VDIR) {
			error = ext2_dir_isempty(&em->em_fs, &t->en_inode);
			if (error != 0) {
				goto unlock;
			}
		}
		error = ext2_dir_replace(&em->em_fs, td->en_ino, &td->en_inode,
		    tcnp->cn_nameptr, (size_t)tcnp->cn_namelen, f->en_ino, ext2_vtype_to_ft(f->en_type), NULL);
		if (error != 0) {
			goto unlock;
		}
		if (t->en_type == VDIR) {
			t->en_inode.i_links_count = 0;
			if (td->en_inode.i_links_count > 2) {
				td->en_inode.i_links_count--;
			}
		} else if (t->en_inode.i_links_count > 0) {
			t->en_inode.i_links_count--;
		}
		t->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, t->en_ino, &t->en_inode);
	} else {
		if (dst_err == 0) {
			error = EEXIST;
			goto unlock;
		}
		error = ext2_dir_add(&em->em_fs, td->en_ino, &td->en_inode,
		    tcnp->cn_nameptr, (size_t)tcnp->cn_namelen, f->en_ino, ext2_vtype_to_ft(f->en_type));
		if (error != 0) {
			goto unlock;
		}
	}

	if (ext2_dir_remove(&em->em_fs, fd->en_ino, &fd->en_inode,
	    fcnp->cn_nameptr, (size_t)fcnp->cn_namelen, NULL) != 0) {
		printf("ext2: rename warning: failed removing source entry %.*s\n",
		    (int)fcnp->cn_namelen, fcnp->cn_nameptr);
	}

	if (f->en_type == VDIR && fd != td) {
		(void)ext2_dir_replace(&em->em_fs, f->en_ino, &f->en_inode, "..", 2, td->en_ino, EXT2_FT_DIR, NULL);
		if (fd->en_inode.i_links_count > 2) {
			fd->en_inode.i_links_count--;
		}
		td->en_inode.i_links_count++;
	}
	f->en_parent_ino = td->en_ino;
	f->en_inode.i_ctime = now;
	(void)ext2_inode_write(&em->em_fs, f->en_ino, &f->en_inode);
	fd->en_inode.i_mtime = fd->en_inode.i_ctime = now;
	(void)ext2_inode_write(&em->em_fs, fd->en_ino, &fd->en_inode);
	if (td != fd) {
		td->en_inode.i_mtime = td->en_inode.i_ctime = now;
		(void)ext2_inode_write(&em->em_fs, td->en_ino, &td->en_inode);
	}

unlock:
	lck_mtx_unlock(&em->em_lock);
	lck_mtx_unlock(&em->em_rename_lock);
	if (error == 0) {
		cache_purge(fvp);
		if (tvp != NULLVP) {
			cache_purge(tvp);
		}
		vnode_update_identity(fvp, tdvp, tcnp->cn_nameptr, tcnp->cn_namelen, tcnp->cn_hash,
		    VNODE_UPDATE_PARENT | VNODE_UPDATE_NAME);
	}
	return error;
}

/* ---- Extended attributes ---- */

static int
ext2_vnop_getxattr(struct vnop_getxattr_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = node->en_mount;
	uint8_t dummy = 0;
	uint8_t *buf = NULL;
	size_t out_len = 0, cap = 0;
	int error;

	if (strcmp(ap->a_name, EXT2_XATTR_BSDFLAGS) == 0) {
		return ENOATTR;
	}
	if (ap->a_uio != NULL) {
		cap = (size_t)uio_resid(ap->a_uio);
		if (cap > 4096) {
			cap = 4096;
		}
		if (cap > 0) {
			buf = kalloc_data(cap, Z_WAITOK);
			if (buf == NULL) {
				return ENOMEM;
			}
		} else {
			/* Non-NULL zero-length uio must get ERANGE if value_size > 0 */
			buf = &dummy;
		}
	}
	lck_mtx_lock(&em->em_lock);
	error = ext2_xattr_get(&em->em_fs, &node->en_inode, ap->a_name, buf, cap, &out_len);
	lck_mtx_unlock(&em->em_lock);

	if (error == 0) {
		if (ap->a_size != NULL) {
			*ap->a_size = out_len;
		}
		if (ap->a_uio != NULL && out_len > 0) {
			error = uiomove((caddr_t)buf, (int)out_len, ap->a_uio);
		}
	}
	if (buf != NULL && buf != &dummy) {
		kfree_data(buf, cap);
	}
	return error;
}

static int
ext2_vnop_setxattr(struct vnop_setxattr_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = node->en_mount;
	size_t len = (ap->a_uio != NULL) ? (size_t)uio_resid(ap->a_uio) : 0;
	uint8_t *buf = NULL;
	int xflags = 0, error = 0;

	if (strcmp(ap->a_name, EXT2_XATTR_BSDFLAGS) == 0) {
		return EPERM;
	}
	if (len > 4096) {
		return ENOSPC;
	}
	if (len > 0) {
		buf = kalloc_data(len, Z_WAITOK);
		if (buf == NULL) {
			return ENOMEM;
		}
		error = uiomove((caddr_t)buf, (int)len, ap->a_uio);
		if (error != 0) {
			kfree_data(buf, len);
			return error;
		}
	}
	if (ap->a_options & XATTR_CREATE)  xflags |= EXT2_XATTR_CREATE;
	if (ap->a_options & XATTR_REPLACE) xflags |= EXT2_XATTR_REPLACE;

	lck_mtx_lock(&em->em_lock);
	error = ext2_xattr_set(&em->em_fs, node->en_ino, &node->en_inode, ap->a_name, buf, len, xflags);
	if (error == 0) {
		node->en_inode.i_ctime = ext2_now_sec();
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
	}
	lck_mtx_unlock(&em->em_lock);

	if (buf != NULL) {
		kfree_data(buf, len);
	}
	return error;
}

static int
ext2_vnop_removexattr(struct vnop_removexattr_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = node->en_mount;
	int error;

	if (strcmp(ap->a_name, EXT2_XATTR_BSDFLAGS) == 0) {
		return ENOATTR;
	}
	lck_mtx_lock(&em->em_lock);
	error = ext2_xattr_remove(&em->em_fs, node->en_ino, &node->en_inode, ap->a_name);
	if (error == 0) {
		node->en_inode.i_ctime = ext2_now_sec();
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
	}
	lck_mtx_unlock(&em->em_lock);
	return error;
}

static int
ext2_vnop_listxattr(struct vnop_listxattr_args *ap)
{
	struct ext2_node *node = EXT2_NODE(ap->a_vp);
	struct ext2_mount *em = node->en_mount;
	char *raw = kalloc_data(4096, Z_WAITOK);
	char *filtered = kalloc_data(4096, Z_WAITOK);
	size_t raw_len = 0, out_len = 0;
	int error;

	if (raw == NULL || filtered == NULL) {
		if (raw) kfree_data(raw, 4096);
		if (filtered) kfree_data(filtered, 4096);
		return ENOMEM;
	}
	lck_mtx_lock(&em->em_lock);
	error = ext2_xattr_list(&em->em_fs, &node->en_inode, raw, 4096, &raw_len);
	lck_mtx_unlock(&em->em_lock);

	if (error == 0) {
		for (size_t pos = 0; pos < raw_len;) {
			size_t slen = strlen(raw + pos);
			if (strcmp(raw + pos, EXT2_XATTR_BSDFLAGS) != 0) {
				memcpy(filtered + out_len, raw + pos, slen + 1u);
				out_len += slen + 1u;
			}
			pos += slen + 1u;
		}
		if (ap->a_size != NULL) {
			*ap->a_size = out_len;
		}
		if (ap->a_uio != NULL) {
			if ((size_t)uio_resid(ap->a_uio) < out_len) {
				error = ERANGE;
			} else if (out_len > 0) {
				error = uiomove(filtered, (int)out_len, ap->a_uio);
			}
		}
	}
	kfree_data(filtered, 4096);
	kfree_data(raw, 4096);
	return error;
}

/* ---- Inactive, Reclaim, Misc VNOPs ---- */

static int
ext2_inactive(struct vnop_inactive_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;
	bool unlinked;

	lck_mtx_lock(&em->em_lock);
	unlinked = (node->en_inode.i_links_count == 0);
	lck_mtx_unlock(&em->em_lock);

	if (unlinked) {
		/*
		 * Tear down UBC here, but defer freeing on-disk inode/blocks until ext2_reclaim()
		 * AFTER node is removed from em_hash so no concurrent create can reuse en_ino while
		 * this vnode is still hashed.
		 */
		if (node->en_type == VREG) {
			lck_rw_lock_exclusive(&node->en_io_lock);
			(void)ubc_setsize(vp, 0);
			lck_rw_unlock_exclusive(&node->en_io_lock);
		}
		vnode_recycle(vp);
	} else if (node->en_dirty) {
		lck_mtx_lock(&em->em_lock);
		if (node->en_dirty && node->en_inode.i_dtime == 0) {
			(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
			node->en_dirty = false;
		}
		lck_mtx_unlock(&em->em_lock);
	}
	return 0;
}

static int
ext2_reclaim(struct vnop_reclaim_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct ext2_node *node = EXT2_NODE(vp);
	struct ext2_mount *em = node->en_mount;

	cache_purge(vp);

	lck_mtx_lock(&em->em_lock);
	/* Unhash and clear en_vp FIRST before releasing on-disk inode number back to the bitmap */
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
	node->en_vp = NULLVP;

	if (node->en_inode.i_links_count == 0 && node->en_inode.i_dtime == 0) {
		if (!ext2_is_fast_symlink(&em->em_fs, &node->en_inode)) {
			(void)ext2_truncate_blocks(&em->em_fs, node->en_ino, &node->en_inode, 0);
		}
		(void)ext2_xattr_free_all(&em->em_fs, node->en_ino, &node->en_inode);
		(void)ext2_inode_free(&em->em_fs, node->en_ino, (node->en_type == VDIR));
		node->en_inode.i_dtime = 1u;
		node->en_dirty = false;
	} else if (node->en_dirty && node->en_inode.i_dtime == 0) {
		(void)ext2_inode_write(&em->em_fs, node->en_ino, &node->en_inode);
		node->en_dirty = false;
	}
	lck_mtx_unlock(&em->em_lock);

	vnode_clearfsnode(vp);
	lck_rw_destroy(&node->en_io_lock, &ext2_lck_grp);
	kfree_type(struct ext2_node, node);
	return 0;
}

static int
ext2_pathconf(struct vnop_pathconf_args *ap)
{
	switch (ap->a_name) {
	case _PC_LINK_MAX:        *ap->a_retval = EXT2_LINK_MAX; return 0;
	case _PC_NAME_MAX:        *ap->a_retval = EXT2_NAME_LEN; return 0;
	case _PC_PATH_MAX:        *ap->a_retval = PATH_MAX; return 0;
	case _PC_NO_TRUNC:        *ap->a_retval = 1; return 0;
	case _PC_CHOWN_RESTRICTED:*ap->a_retval = 1; return 0;
	case _PC_CASE_SENSITIVE:  *ap->a_retval = 1; return 0;
	case _PC_CASE_PRESERVING: *ap->a_retval = 1; return 0;
	case _PC_FILESIZEBITS:    *ap->a_retval = 42; return 0;
	default:                  return EINVAL;
	}
}

static int
ext2_ioctl(struct vnop_ioctl_args *ap)
{
	switch (ap->a_command) {
	case F_FULLFSYNC:
	case F_BARRIERFSYNC:
		return VNOP_FSYNC(ap->a_vp, MNT_WAIT, ap->a_context);
	default:
		return ENOTTY;
	}
}

static int
ext2_select(__unused struct vnop_select_args *ap)
{
	return 1;
}

typedef int (*VOPFUNC)(void *);

static const struct vnodeopv_entry_desc ext2_vnodeop_entries[] = {
	{ .opve_op = &vnop_default_desc,    .opve_impl = (VOPFUNC)vn_default_error },
	{ .opve_op = &vnop_lookup_desc,     .opve_impl = (VOPFUNC)ext2_lookup },
	{ .opve_op = &vnop_create_desc,     .opve_impl = (VOPFUNC)ext2_create },
	{ .opve_op = &vnop_mknod_desc,      .opve_impl = (VOPFUNC)ext2_mknod },
	{ .opve_op = &vnop_open_desc,       .opve_impl = (VOPFUNC)ext2_open },
	{ .opve_op = &vnop_close_desc,      .opve_impl = (VOPFUNC)ext2_close },
	{ .opve_op = &vnop_access_desc,     .opve_impl = (VOPFUNC)ext2_access },
	{ .opve_op = &vnop_getattr_desc,    .opve_impl = (VOPFUNC)ext2_getattr },
	{ .opve_op = &vnop_setattr_desc,    .opve_impl = (VOPFUNC)ext2_setattr },
	{ .opve_op = &vnop_read_desc,       .opve_impl = (VOPFUNC)ext2_read },
	{ .opve_op = &vnop_write_desc,      .opve_impl = (VOPFUNC)ext2_write },
	{ .opve_op = &vnop_ioctl_desc,      .opve_impl = (VOPFUNC)ext2_ioctl },
	{ .opve_op = &vnop_select_desc,     .opve_impl = (VOPFUNC)ext2_select },
	{ .opve_op = &vnop_fsync_desc,      .opve_impl = (VOPFUNC)ext2_fsync },
	{ .opve_op = &vnop_remove_desc,     .opve_impl = (VOPFUNC)ext2_remove },
	{ .opve_op = &vnop_link_desc,       .opve_impl = (VOPFUNC)ext2_link },
	{ .opve_op = &vnop_rename_desc,     .opve_impl = (VOPFUNC)ext2_rename },
	{ .opve_op = &vnop_mkdir_desc,      .opve_impl = (VOPFUNC)ext2_mkdir },
	{ .opve_op = &vnop_rmdir_desc,      .opve_impl = (VOPFUNC)ext2_rmdir },
	{ .opve_op = &vnop_symlink_desc,    .opve_impl = (VOPFUNC)ext2_symlink },
	{ .opve_op = &vnop_readdir_desc,    .opve_impl = (VOPFUNC)ext2_readdir },
	{ .opve_op = &vnop_readlink_desc,   .opve_impl = (VOPFUNC)ext2_readlink },
	{ .opve_op = &vnop_inactive_desc,   .opve_impl = (VOPFUNC)ext2_inactive },
	{ .opve_op = &vnop_reclaim_desc,    .opve_impl = (VOPFUNC)ext2_reclaim },
	{ .opve_op = &vnop_pathconf_desc,   .opve_impl = (VOPFUNC)ext2_pathconf },
	{ .opve_op = &vnop_mmap_desc,       .opve_impl = (VOPFUNC)ext2_mmap },
	{ .opve_op = &vnop_mnomap_desc,     .opve_impl = (VOPFUNC)ext2_mnomap },
	{ .opve_op = &vnop_pagein_desc,     .opve_impl = (VOPFUNC)ext2_pagein },
	{ .opve_op = &vnop_pageout_desc,    .opve_impl = (VOPFUNC)ext2_pageout },
	{ .opve_op = &vnop_blktooff_desc,   .opve_impl = (VOPFUNC)ext2_blktooff },
	{ .opve_op = &vnop_offtoblk_desc,   .opve_impl = (VOPFUNC)ext2_offtoblk },
	{ .opve_op = &vnop_blockmap_desc,   .opve_impl = (VOPFUNC)ext2_blockmap },
	{ .opve_op = &vnop_strategy_desc,   .opve_impl = (VOPFUNC)ext2_strategy },
	{ .opve_op = &vnop_getxattr_desc,   .opve_impl = (VOPFUNC)ext2_vnop_getxattr },
	{ .opve_op = &vnop_setxattr_desc,   .opve_impl = (VOPFUNC)ext2_vnop_setxattr },
	{ .opve_op = &vnop_removexattr_desc,.opve_impl = (VOPFUNC)ext2_vnop_removexattr },
	{ .opve_op = &vnop_listxattr_desc,  .opve_impl = (VOPFUNC)ext2_vnop_listxattr },
	{ .opve_op = (struct vnodeop_desc *)NULL, .opve_impl = (VOPFUNC)NULL }
};

const struct vnodeopv_desc ext2_vnodeop_opv_desc = {
	.opv_desc_vector_p = &ext2_vnodeop_p,
	.opv_desc_ops      = ext2_vnodeop_entries
};
