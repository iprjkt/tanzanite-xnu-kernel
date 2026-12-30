/*
 * Host unit tests for the portable ext2 on-disk engine (kernel/overlay/bsd/miscfs/ext2/ext2_core.c).
 * Formats real ext2 images via mke2fs, exercises allocator, indirect blocks, truncate, directories,
 * rename, hardlinks, symlinks, xattrs, and dirty mounts, and verifies every image with e2fsck -f -n.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define EXT2_HOST_TEST 1
#include "miscfs/ext2/ext2_core.c"

static int
host_read_blk(void *ctx, uint32_t blk, void *buf)
{
	int fd = *(int *)ctx;
	ssize_t n = pread(fd, buf, 4096, (off_t)blk * 4096);
	return (n == 4096) ? 0 : EIO;
}

static int
host_write_blk(void *ctx, uint32_t blk, const void *buf, bool sync)
{
	int fd = *(int *)ctx;
	ssize_t n = pwrite(fd, buf, 4096, (off_t)blk * 4096);
	if (n != 4096) {
		return EIO;
	}
	if (sync) {
		(void)fsync(fd);
	}
	return 0;
}

static int
host_sync_dev(void *ctx)
{
	int fd = *(int *)ctx;
	return fsync(fd) == 0 ? 0 : EIO;
}

static uint32_t
host_now_sec(void *ctx)
{
	(void)ctx;
	return (uint32_t)time(NULL);
}

static const struct ext2_bio host_bio = {
	.read_blk  = host_read_blk,
	.write_blk = host_write_blk,
	.sync_dev  = host_sync_dev,
	.now_sec   = host_now_sec,
};

static int
make_image(char *path, size_t cap, size_t mb)
{
	int fd;
	char cmd[512];

	snprintf(path, cap, "/tmp/ext2_test_%d_XXXXXX.img", (int)getpid());
	fd = mkstemps(path, 4);
	if (fd < 0) {
		perror("mkstemps");
		exit(1);
	}
	if (ftruncate(fd, (off_t)mb * 1024 * 1024) != 0) {
		perror("ftruncate");
		exit(1);
	}
	snprintf(cmd, sizeof(cmd),
	    "mke2fs -q -F -t ext2 -b 4096 -I 256 -O filetype,ext_attr,sparse_super,large_file -m 1 -L testvar '%s'",
	    path);
	if (system(cmd) != 0) {
		fprintf(stderr, "mke2fs failed on %s\n", path);
		unlink(path);
		exit(1);
	}
	return fd;
}

static void
assert_e2fsck_clean(const char *path)
{
	char cmd[512];
	int rc;

	snprintf(cmd, sizeof(cmd), "e2fsck -f -n '%s' >/tmp/ext2_fsck_%d.log 2>&1", path, (int)getpid());
	rc = system(cmd);
	if (rc != 0) {
		char logp[128];
		FILE *fp;
		int ch;

		fprintf(stderr, "FAIL: e2fsck -f -n failed (rc=%d) on %s:\n", rc, path);
		snprintf(logp, sizeof(logp), "/tmp/ext2_fsck_%d.log", (int)getpid());
		fp = fopen(logp, "r");
		if (fp) {
			while ((ch = fgetc(fp)) != EOF) {
				fputc(ch, stderr);
			}
			fclose(fp);
		}
		unlink(logp);
		unlink(path);
		exit(1);
	}
	{
		char logp[128];
		snprintf(logp, sizeof(logp), "/tmp/ext2_fsck_%d.log", (int)getpid());
		unlink(logp);
	}
}

#define CHECK(cond, msg) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
		exit(1); \
	} \
} while (0)

static void
init_new_inode(struct ext2_inode *in, uint16_t mode, uint32_t uid, uint32_t gid, uint32_t now)
{
	memset(in, 0, sizeof(*in));
	in->i_mode = mode;
	ext2_inode_set_uid(in, uid);
	ext2_inode_set_gid(in, gid);
	in->i_links_count = 1;
	in->i_atime = in->i_ctime = in->i_mtime = in->i_crtime = now;
	in->i_extra_isize = 28;
}

static void
test_mount_and_stat(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = true;
	struct ext2_inode root;

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open clean ext2");
	CHECK(!dirty, "fresh image should not be dirty");
	CHECK(fs.block_size == 4096, "block_size == 4096");
	CHECK(fs.inode_size == 256, "inode_size == 256");
	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root inode");
	CHECK((root.i_mode & EXT2_S_IFMT) == EXT2_S_IFDIR, "root is dir");
	CHECK(ext2_fs_close(&fs) == 0, "close ext2");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_indirect_and_truncate(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	uint32_t free_before, ino = 0;
	struct ext2_inode root, file;
	uint8_t blk[4096], rblk[4096];

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open");
	free_before = fs.sb.s_free_blocks_count;

	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root");
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, false, &ino) == 0, "alloc file inode");
	init_new_inode(&file, EXT2_S_IFREG | 0644, 501, 501, host_now_sec(NULL));
	CHECK(ext2_inode_write(&fs, ino, &file) == 0, "write file inode");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "big.bin", 7, ino, EXT2_FT_REG_FILE) == 0, "add big.bin");

	/* Write blocks across direct (0, 11), single-indirect (12, 1035), and double-indirect (1036, 1500) with holes! */
	uint32_t test_lblks[] = { 0, 1, 11, 12, 500, 1035, 1036, 1037, 1500 };
	for (size_t i = 0; i < sizeof(test_lblks) / sizeof(test_lblks[0]); i++) {
		uint32_t lblk = test_lblks[i];
		uint32_t pblk = 0, run = 0;

		CHECK(ext2_bmap(&fs, ino, &file, lblk, true, &pblk, &run) == 0, "bmap alloc");
		CHECK(pblk != 0, "allocated pblk non-zero");
		memset(blk, (int)(0xA0 + i), sizeof(blk));
		CHECK(host_write_blk(&fd, pblk, blk, false) == 0, "write data blk");
	}
	ext2_inode_set_size(&file, (uint64_t)1501 * 4096);
	CHECK(ext2_inode_write(&fs, ino, &file) == 0, "write sized file");

	/* Verify hole at lblk=50 reads as pblk=0 and written blocks verify */
	{
		uint32_t pblk = 999, run = 0;
		CHECK(ext2_bmap(&fs, ino, &file, 50, false, &pblk, &run) == 0 && pblk == 0, "hole is 0");
		for (size_t i = 0; i < sizeof(test_lblks) / sizeof(test_lblks[0]); i++) {
			CHECK(ext2_bmap(&fs, ino, &file, test_lblks[i], false, &pblk, &run) == 0 && pblk != 0, "bmap lookup");
			CHECK(host_read_blk(&fd, pblk, rblk) == 0, "read back");
			CHECK(rblk[0] == (uint8_t)(0xA0 + i) && rblk[4095] == (uint8_t)(0xA0 + i), "data matches");
		}
	}

	/* Sync & check e2fsck mid-flight with sparse 2x-indirect file intact */
	CHECK(ext2_fs_sync(&fs) == 0, "sync mid");
	assert_e2fsck_clean(path);

	/* Truncate down to single-indirect boundary (501 blocks), then down to 0 */
	CHECK(ext2_truncate_blocks(&fs, ino, &file, (uint64_t)501 * 4096) == 0, "truncate to 501 blks");
	CHECK(ext2_inode_write(&fs, ino, &file) == 0, "write inode after mid-trunc");
	CHECK(ext2_fs_sync(&fs) == 0, "sync after mid-trunc");
	assert_e2fsck_clean(path);

	CHECK(ext2_truncate_blocks(&fs, ino, &file, 0) == 0, "truncate to 0");
	CHECK(file.i_blocks == 0, "i_blocks == 0 after full truncate");
	CHECK(ext2_inode_write(&fs, ino, &file) == 0, "write inode after full trunc");
	CHECK(fs.sb.s_free_blocks_count == free_before, "all data & indirect blocks freed with zero leaks");

	CHECK(ext2_fs_close(&fs) == 0, "close");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_dir_rename_and_links(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	struct ext2_inode root, d1, d2, f;
	uint32_t d1_ino = 0, d2_ino = 0;

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open");
	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root");

	/* Create d1 and d2 under root */
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, true, &d1_ino) == 0, "alloc d1");
	init_new_inode(&d1, EXT2_S_IFDIR | 0755, 0, 0, host_now_sec(NULL));
	d1.i_links_count = 2;
	CHECK(ext2_dir_add(&fs, d1_ino, &d1, ".", 1, d1_ino, EXT2_FT_DIR) == 0, "d1 .");
	CHECK(ext2_dir_add(&fs, d1_ino, &d1, "..", 2, EXT2_ROOT_INO, EXT2_FT_DIR) == 0, "d1 ..");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "dir1", 4, d1_ino, EXT2_FT_DIR) == 0, "root->dir1");
	root.i_links_count++;
	CHECK(ext2_inode_write(&fs, EXT2_ROOT_INO, &root) == 0, "write root");

	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, true, &d2_ino) == 0, "alloc d2");
	init_new_inode(&d2, EXT2_S_IFDIR | 0755, 0, 0, host_now_sec(NULL));
	d2.i_links_count = 2;
	CHECK(ext2_dir_add(&fs, d2_ino, &d2, ".", 1, d2_ino, EXT2_FT_DIR) == 0, "d2 .");
	CHECK(ext2_dir_add(&fs, d2_ino, &d2, "..", 2, EXT2_ROOT_INO, EXT2_FT_DIR) == 0, "d2 ..");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "dir2", 4, d2_ino, EXT2_FT_DIR) == 0, "root->dir2");
	root.i_links_count++;
	CHECK(ext2_inode_write(&fs, EXT2_ROOT_INO, &root) == 0, "write root 2");

	/* Populate dir1 with 200 files (forces multi-block directory) */
	uint32_t file_inos[200];
	for (int i = 0; i < 200; i++) {
		char nm[64];
		snprintf(nm, sizeof(nm), "long_test_filename_number_%03d.dat", i);
		CHECK(ext2_inode_alloc(&fs, d1_ino, false, &file_inos[i]) == 0, "alloc file");
		init_new_inode(&f, EXT2_S_IFREG | 0644, 501, 501, host_now_sec(NULL));
		CHECK(ext2_inode_write(&fs, file_inos[i], &f) == 0, "write file");
		CHECK(ext2_dir_add(&fs, d1_ino, &d1, nm, strlen(nm), file_inos[i], EXT2_FT_REG_FILE) == 0, "add file");
	}
	CHECK(ext2_inode_size(&d1) > 4096, "dir1 grew beyond 1 block");

	/* Hardlink file 0 into dir2 */
	CHECK(ext2_inode_read(&fs, file_inos[0], &f) == 0, "read f0");
	f.i_links_count++;
	CHECK(ext2_inode_write(&fs, file_inos[0], &f) == 0, "inc link f0");
	CHECK(ext2_dir_add(&fs, d2_ino, &d2, "linked_0", 8, file_inos[0], EXT2_FT_REG_FILE) == 0, "link f0 in d2");

	/* Remove odd files from dir1 */
	for (int i = 1; i < 200; i += 2) {
		char nm[64];
		uint32_t rem = 0;
		snprintf(nm, sizeof(nm), "long_test_filename_number_%03d.dat", i);
		CHECK(ext2_dir_remove(&fs, d1_ino, &d1, nm, strlen(nm), &rem) == 0 && rem == file_inos[i], "rm odd");
		CHECK(ext2_inode_free(&fs, rem, false) == 0, "free odd");
	}

	/* Verify dir_find_name finds dir1 in root */
	char found[64] = {0};
	CHECK(ext2_dir_find_name(&fs, &root, d1_ino, found, sizeof(found)) == 0 && strcmp(found, "dir1") == 0, "find_name dir1");
	CHECK(ext2_dir_isempty(&fs, &d1) == ENOTEMPTY, "d1 not empty");

	/* Move dir2 inside dir1 (updating .. and link counts) */
	{
		uint32_t old = 0;
		CHECK(ext2_dir_remove(&fs, EXT2_ROOT_INO, &root, "dir2", 4, &old) == 0 && old == d2_ino, "rm dir2 from root");
		root.i_links_count--;
		CHECK(ext2_inode_write(&fs, EXT2_ROOT_INO, &root) == 0, "write root");
		CHECK(ext2_dir_add(&fs, d1_ino, &d1, "moved_dir2", 10, d2_ino, EXT2_FT_DIR) == 0, "add moved_dir2");
		d1.i_links_count++;
		CHECK(ext2_inode_write(&fs, d1_ino, &d1) == 0, "write d1");
		CHECK(ext2_dir_replace(&fs, d2_ino, &d2, "..", 2, d1_ino, EXT2_FT_DIR, &old) == 0 && old == EXT2_ROOT_INO, "update ..");
	}

	CHECK(ext2_fs_close(&fs) == 0, "close");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_xattr_and_flags(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	struct ext2_inode root, f;
	uint32_t ino = 0;
	char buf[256];
	size_t out_len = 0;

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open");
	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root");
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, false, &ino) == 0, "alloc");
	init_new_inode(&f, EXT2_S_IFREG | 0644, 501, 501, host_now_sec(NULL));
	CHECK(ext2_inode_write(&fs, ino, &f) == 0, "write");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "xfile", 5, ino, EXT2_FT_REG_FILE) == 0, "add xfile");

	/* Set multiple Apple xattrs */
	const char *v1 = "sec-acl-payload-1234";
	const char *v2 = "quarantine-value";
	CHECK(ext2_xattr_set(&fs, ino, &f, "com.apple.system.Security", v1, strlen(v1), EXT2_XATTR_CREATE) == 0, "set x1");
	CHECK(ext2_xattr_set(&fs, ino, &f, "com.apple.quarantine", v2, strlen(v2), EXT2_XATTR_CREATE) == 0, "set x2");
	CHECK(f.i_file_acl != 0 && f.i_blocks == 8, "xattr block allocated and counted in i_blocks");

	/* Replace x1 with longer value */
	const char *v1b = "updated-longer-security-payload-9876543210";
	CHECK(ext2_xattr_set(&fs, ino, &f, "com.apple.system.Security", v1b, strlen(v1b), EXT2_XATTR_REPLACE) == 0, "replace x1");

	/* Get & verify */
	memset(buf, 0, sizeof(buf));
	CHECK(ext2_xattr_get(&fs, &f, "com.apple.system.Security", buf, sizeof(buf), &out_len) == 0, "get x1");
	CHECK(out_len == strlen(v1b) && memcmp(buf, v1b, out_len) == 0, "x1 value matches");

	/* List & verify */
	memset(buf, 0, sizeof(buf));
	CHECK(ext2_xattr_list(&fs, &f, buf, sizeof(buf), &out_len) == 0, "list xattrs");
	CHECK(out_len == strlen("com.apple.system.Security") + 1 + strlen("com.apple.quarantine") + 1, "list total len");

	/* Verify e2fsck approves our xattr block hashes, sorting, and refcount! */
	CHECK(ext2_fs_sync(&fs) == 0, "sync");
	assert_e2fsck_clean(path);

	/* Remove one, then free all */
	CHECK(ext2_xattr_remove(&fs, ino, &f, "com.apple.quarantine") == 0, "remove x2");
	CHECK(ext2_xattr_get(&fs, &f, "com.apple.quarantine", buf, sizeof(buf), &out_len) == ENOATTR ||
	      ext2_xattr_get(&fs, &f, "com.apple.quarantine", buf, sizeof(buf), &out_len) == ENODATA, "x2 gone");
	CHECK(ext2_xattr_free_all(&fs, ino, &f) == 0, "free all xattrs");
	CHECK(f.i_file_acl == 0 && f.i_blocks == 0, "xattr block freed");

	CHECK(ext2_fs_close(&fs) == 0, "close");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_dirty_mount(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	uint8_t blk[4096];

	/* Simulate unclean shutdown by clearing EXT2_VALID_FS */
	CHECK(host_read_blk(&fd, 0, blk) == 0, "read sb blk");
	struct ext2_super_block *sb = (struct ext2_super_block *)(blk + 1024);
	sb->s_state &= (uint16_t)~EXT2_VALID_FS;
	CHECK(host_write_blk(&fd, 0, blk, true) == 0, "write dirty sb");

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open dirty fs RW");
	CHECK(dirty, "reported was_dirty == true");
	CHECK(ext2_fs_close(&fs) == 0, "clean close restores EXT2_VALID_FS");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_fast_symlink_with_xattr_and_cow(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	struct ext2_inode root, lnk, f2;
	uint32_t lnk_ino = 0, f2_ino = 0, free_before;

	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open");
	free_before = fs.sb.s_free_blocks_count;
	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root");

	/* Fast symlink (<60 bytes) + xattr (i_blocks becomes 8, MUST still be fast symlink!) */
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, false, &lnk_ino) == 0, "alloc symlink");
	init_new_inode(&lnk, EXT2_S_IFLNK | 0777, 0, 0, host_now_sec(NULL));
	const char *tgt = "/hakios/jb-rw/procursus";
	memcpy(lnk.i_block, tgt, strlen(tgt));
	ext2_inode_set_size(&lnk, strlen(tgt));
	CHECK(ext2_inode_write(&fs, lnk_ino, &lnk) == 0, "write symlink");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "jb", 2, lnk_ino, EXT2_FT_SYMLINK) == 0, "add jb");

	CHECK(ext2_xattr_set(&fs, lnk_ino, &lnk, "com.apple.system.Security", "acl", 3, 0) == 0, "set xattr on symlink");
	CHECK(lnk.i_file_acl != 0 && lnk.i_blocks == 8, "symlink xattr uses 8 sectors");
	CHECK(ext2_is_fast_symlink(&fs, &lnk), "fast symlink with xattr MUST still be fast symlink");

	/* Calling ext2_truncate_blocks on fast symlink must be a safe no-op (never free ASCII target as pblk!) */
	CHECK(ext2_truncate_blocks(&fs, lnk_ino, &lnk, 0) == 0, "truncate fast symlink is safe no-op");
	CHECK(memcmp(lnk.i_block, tgt, strlen(tgt)) == 0, "symlink target untouched");

	/* Simulate Linux shared xattr block (h_refcount = 2) on a second file and verify CoW modify + refcount free */
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, false, &f2_ino) == 0, "alloc f2");
	init_new_inode(&f2, EXT2_S_IFREG | 0644, 501, 501, host_now_sec(NULL));
	f2.i_file_acl = lnk.i_file_acl;
	f2.i_blocks = 8;
	CHECK(ext2_inode_write(&fs, f2_ino, &f2) == 0, "write f2");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "f2", 2, f2_ino, EXT2_FT_REG_FILE) == 0, "add f2");
	{
		uint8_t xblk[4096];
		CHECK(host_read_blk(&fd, lnk.i_file_acl, xblk) == 0, "read xblk");
		((struct ext2_xattr_header *)xblk)->h_refcount = 2;
		CHECK(host_write_blk(&fd, lnk.i_file_acl, xblk, true) == 0, "bump refcount=2");
	}
	uint32_t orig_acl = lnk.i_file_acl;
	CHECK(ext2_xattr_set(&fs, f2_ino, &f2, "com.apple.quarantine", "q", 1, 0) == 0, "CoW modify f2 xattr");
	CHECK(f2.i_file_acl != orig_acl, "f2 got new CoW xattr block");
	{
		char got[32] = {0};
		size_t gl = 0;
		CHECK(ext2_xattr_get(&fs, &lnk, "com.apple.system.Security", got, sizeof(got), &gl) == 0 && gl == 3, "lnk xattr intact");
		CHECK(ext2_xattr_get(&fs, &lnk, "com.apple.quarantine", got, sizeof(got), &gl) == ENOATTR, "lnk unaffected by f2 CoW");
	}
	CHECK(ext2_fs_sync(&fs) == 0, "sync");
	assert_e2fsck_clean(path);

	/* Clean up both xattrs and verify zero block leaks */
	CHECK(ext2_xattr_free_all(&fs, lnk_ino, &lnk) == 0, "free lnk xattr");
	CHECK(ext2_xattr_free_all(&fs, f2_ino, &f2) == 0, "free f2 xattr");
	CHECK(fs.sb.s_free_blocks_count == free_before, "zero block leaks after CoW xattr free");

	CHECK(ext2_fs_close(&fs) == 0, "close");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

static void
test_ro_compat_and_multiblock_bmap(void)
{
	char path[256];
	int fd = make_image(path, sizeof(path), 32);
	struct ext2_fs fs;
	bool dirty = false;
	uint8_t blk[4096];

	/* Unsupported ro_compat bit must be rejected on RW mount */
	CHECK(host_read_blk(&fd, 0, blk) == 0, "read sb");
	struct ext2_super_block *sb = (struct ext2_super_block *)(blk + 1024);
	uint32_t orig_roc = sb->s_feature_ro_compat;
	sb->s_feature_ro_compat |= 0x0400u; /* METADATA_CSUM */
	CHECK(host_write_blk(&fd, 0, blk, true) == 0, "write bad ro_compat");
	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == ENOTSUP, "reject unsupported ro_compat RW");
	sb->s_feature_ro_compat = orig_roc;
	CHECK(host_write_blk(&fd, 0, blk, true) == 0, "restore ro_compat");

	/* Multi-block extent allocation via ext2_bmap_ex */
	CHECK(ext2_fs_open(&fs, &host_bio, &fd, false, &dirty) == 0, "open");
	struct ext2_inode root, f;
	uint32_t ino = 0, pblk = 0, run = 0;
	bool idirty = false;
	CHECK(ext2_inode_read(&fs, EXT2_ROOT_INO, &root) == 0, "read root");
	CHECK(ext2_inode_alloc(&fs, EXT2_ROOT_INO, false, &ino) == 0, "alloc");
	init_new_inode(&f, EXT2_S_IFREG | 0644, 501, 501, host_now_sec(NULL));
	CHECK(ext2_inode_write(&fs, ino, &f) == 0, "write");
	CHECK(ext2_dir_add(&fs, EXT2_ROOT_INO, &root, "multi", 5, ino, EXT2_FT_REG_FILE) == 0, "add multi");
	CHECK(ext2_bmap_ex(&fs, ino, &f, 0, 12, EXT2_BMAP_ALLOC | EXT2_BMAP_DEFER_INODE, &pblk, &run, &idirty) == 0, "multi alloc");
	CHECK(pblk != 0 && run > 1 && idirty, "allocated contiguous run and marked inode dirty");
	ext2_inode_set_size(&f, (uint64_t)run * 4096);
	CHECK(ext2_inode_write(&fs, ino, &f) == 0, "flush dirty inode");
	CHECK(ext2_fs_close(&fs) == 0, "close");
	close(fd);
	assert_e2fsck_clean(path);
	unlink(path);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*fn)(void); } tests[] = {
		{ "mount_and_stat",                test_mount_and_stat },
		{ "indirect_and_truncate",         test_indirect_and_truncate },
		{ "dir_rename_and_links",          test_dir_rename_and_links },
		{ "xattr_and_flags",               test_xattr_and_flags },
		{ "dirty_mount",                   test_dirty_mount },
		{ "fast_symlink_with_xattr_and_cow", test_fast_symlink_with_xattr_and_cow },
		{ "ro_compat_and_multiblock_bmap", test_ro_compat_and_multiblock_bmap },
	};
	if (argc < 2) {
		for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
			printf("%s\n", tests[i].name);
		}
		return 0;
	}
	for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		if (strcmp(argv[1], tests[i].name) == 0) {
			tests[i].fn();
			printf("%-24s ok\n", tests[i].name);
			return 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 1;
}
