/*
 * Standard Linux ext2 (rev 1, 4 KiB block, 256 B inode) on-disk format definitions.
 * Strictly little-endian, matching e2fsprogs mke2fs/e2fsck so volumes can be checked
 * and mounted natively from Linux/Recovery as well as XNU.
 */
#ifndef _MISCFS_EXT2_FORMAT_H_
#define _MISCFS_EXT2_FORMAT_H_

#include <stdint.h>

#define EXT2_SUPER_MAGIC                0xEF53u
#define EXT2_SUPER_OFFSET               1024u
#define EXT2_ROOT_INO                   2u
#define EXT2_GOOD_OLD_FIRST_INO         11u
#define EXT2_GOOD_OLD_INODE_SIZE        128u

/* s_state */
#define EXT2_VALID_FS                   0x0001u
#define EXT2_ERROR_FS                   0x0002u

/* s_feature_compat */
#define EXT2_FEATURE_COMPAT_EXT_ATTR    0x0008u

/* s_feature_incompat */
#define EXT2_FEATURE_INCOMPAT_FILETYPE  0x0002u

/* s_feature_ro_compat */
#define EXT2_FEATURE_RO_COMPAT_SPARSE_SUPER 0x0001u
#define EXT2_FEATURE_RO_COMPAT_LARGE_FILE   0x0002u

/* i_flags */
#define EXT2_IMMUTABLE_FL               0x00000010u
#define EXT2_APPEND_FL                  0x00000020u
#define EXT2_NODUMP_FL                  0x00000040u

/* Block pointer indices in i_block[15] */
#define EXT2_NDIR_BLOCKS                12u
#define EXT2_IND_BLOCK                  12u
#define EXT2_DIND_BLOCK                 13u
#define EXT2_TIND_BLOCK                 14u
#define EXT2_N_BLOCKS                   15u

/* Directory entry file types */
#define EXT2_FT_UNKNOWN                 0u
#define EXT2_FT_REG_FILE                1u
#define EXT2_FT_DIR                     2u
#define EXT2_FT_CHRDEV                  3u
#define EXT2_FT_BLKDEV                  4u
#define EXT2_FT_FIFO                    5u
#define EXT2_FT_SOCK                    6u
#define EXT2_FT_SYMLINK                 7u

#define EXT2_NAME_LEN                   255u

/* Extended attribute block definitions */
#define EXT2_XATTR_MAGIC                0xEA020000u
#define EXT2_XATTR_INDEX_USER           1u
#define EXT2_XATTR_PAD_BITS             2u
#define EXT2_XATTR_PAD                  (1u << EXT2_XATTR_PAD_BITS)
#define EXT2_XATTR_ROUND                (EXT2_XATTR_PAD - 1u)
#define EXT2_XATTR_LEN(name_len) \
	(((uint32_t)(name_len) + EXT2_XATTR_ROUND + sizeof(struct ext2_xattr_entry)) & ~EXT2_XATTR_ROUND)
#define EXT2_XATTR_SIZE(size) \
	(((uint32_t)(size) + EXT2_XATTR_ROUND) & ~EXT2_XATTR_ROUND)

struct ext2_super_block {
	uint32_t s_inodes_count;
	uint32_t s_blocks_count;
	uint32_t s_r_blocks_count;
	uint32_t s_free_blocks_count;
	uint32_t s_free_inodes_count;
	uint32_t s_first_data_block;
	uint32_t s_log_block_size;
	uint32_t s_log_frag_size;
	uint32_t s_blocks_per_group;
	uint32_t s_frags_per_group;
	uint32_t s_inodes_per_group;
	uint32_t s_mtime;
	uint32_t s_wtime;
	uint16_t s_mnt_count;
	uint16_t s_max_mnt_count;
	uint16_t s_magic;
	uint16_t s_state;
	uint16_t s_errors;
	uint16_t s_minor_rev_level;
	uint32_t s_lastcheck;
	uint32_t s_checkinterval;
	uint32_t s_creator_os;
	uint32_t s_rev_level;
	uint16_t s_def_resuid;
	uint16_t s_def_resgid;
	/* Rev 1 dynamic fields */
	uint32_t s_first_ino;
	uint16_t s_inode_size;
	uint16_t s_block_group_nr;
	uint32_t s_feature_compat;
	uint32_t s_feature_incompat;
	uint32_t s_feature_ro_compat;
	uint8_t  s_uuid[16];
	char     s_volume_name[16];
	char     s_last_mounted[64];
	uint32_t s_algo_bitmap;
	uint8_t  s_prealloc_blocks;
	uint8_t  s_prealloc_dir_blocks;
	uint16_t s_padding1;
	uint8_t  s_journal_uuid[16];
	uint32_t s_journal_inum;
	uint32_t s_journal_dev;
	uint32_t s_last_orphan;
	uint32_t s_hash_seed[4];
	uint8_t  s_def_hash_version;
	uint8_t  s_reserved_char_pad;
	uint16_t s_reserved_word_pad;
	uint32_t s_default_mount_opts;
	uint32_t s_first_meta_bg;
	uint8_t  s_reserved[760];
};
_Static_assert(sizeof(struct ext2_super_block) == 1024, "ext2_super_block size");

struct ext2_group_desc {
	uint32_t bg_block_bitmap;
	uint32_t bg_inode_bitmap;
	uint32_t bg_inode_table;
	uint16_t bg_free_blocks_count;
	uint16_t bg_free_inodes_count;
	uint16_t bg_used_dirs_count;
	uint16_t bg_pad;
	uint32_t bg_reserved[3];
};
_Static_assert(sizeof(struct ext2_group_desc) == 32, "ext2_group_desc size");

struct ext2_inode {
	uint16_t i_mode;
	uint16_t i_uid;
	uint32_t i_size;
	uint32_t i_atime;
	uint32_t i_ctime;
	uint32_t i_mtime;
	uint32_t i_dtime;
	uint16_t i_gid;
	uint16_t i_links_count;
	uint32_t i_blocks;
	uint32_t i_flags;
	uint32_t i_osd1;
	uint32_t i_block[EXT2_N_BLOCKS];
	uint32_t i_generation;
	uint32_t i_file_acl;
	uint32_t i_size_high;
	uint32_t i_faddr;
	uint8_t  i_frag;
	uint8_t  i_fsize;
	uint16_t i_pad1;
	uint16_t i_uid_high;
	uint16_t i_gid_high;
	uint32_t i_reserved2;
	/* Extended fields for 256-byte inodes */
	uint16_t i_extra_isize;
	uint16_t i_checksum_hi;
	uint32_t i_ctime_extra;
	uint32_t i_mtime_extra;
	uint32_t i_atime_extra;
	uint32_t i_crtime;
	uint32_t i_crtime_extra;
	uint32_t i_version_hi;
	uint8_t  i_extra_pad[100];
};
_Static_assert(sizeof(struct ext2_inode) == 256, "ext2_inode size");

struct ext2_dir_entry_2 {
	uint32_t inode;
	uint16_t rec_len;
	uint8_t  name_len;
	uint8_t  file_type;
	char     name[];
} __attribute__((packed));

struct ext2_xattr_header {
	uint32_t h_magic;
	uint32_t h_refcount;
	uint32_t h_blocks;
	uint32_t h_hash;
	uint32_t h_reserved[4];
};
_Static_assert(sizeof(struct ext2_xattr_header) == 32, "ext2_xattr_header size");

struct ext2_xattr_entry {
	uint8_t  e_name_len;
	uint8_t  e_name_index;
	uint16_t e_value_offs;
	uint32_t e_value_block;
	uint32_t e_value_size;
	uint32_t e_hash;
	char     e_name[];
} __attribute__((packed));

#define EXT2_S_IFMT     0170000u
#define EXT2_S_IFIFO    0010000u
#define EXT2_S_IFCHR    0020000u
#define EXT2_S_IFDIR    0040000u
#define EXT2_S_IFBLK    0060000u
#define EXT2_S_IFREG    0100000u
#define EXT2_S_IFLNK    0120000u
#define EXT2_S_IFSOCK   0140000u

static inline uint64_t
ext2_inode_size(const struct ext2_inode *in)
{
	uint64_t sz = in->i_size;
	if ((in->i_mode & EXT2_S_IFMT) == EXT2_S_IFREG) {
		sz |= ((uint64_t)in->i_size_high << 32);
	}
	return sz;
}

static inline void
ext2_inode_set_size(struct ext2_inode *in, uint64_t sz)
{
	in->i_size = (uint32_t)(sz & 0xFFFFFFFFu);
	if ((in->i_mode & EXT2_S_IFMT) == EXT2_S_IFREG) {
		in->i_size_high = (uint32_t)(sz >> 32);
	} else {
		in->i_size_high = 0;
	}
}

static inline uint32_t
ext2_inode_uid(const struct ext2_inode *in)
{
	return (uint32_t)in->i_uid | ((uint32_t)in->i_uid_high << 16);
}

static inline void
ext2_inode_set_uid(struct ext2_inode *in, uint32_t uid)
{
	in->i_uid = (uint16_t)(uid & 0xFFFFu);
	in->i_uid_high = (uint16_t)(uid >> 16);
}

static inline uint32_t
ext2_inode_gid(const struct ext2_inode *in)
{
	return (uint32_t)in->i_gid | ((uint32_t)in->i_gid_high << 16);
}

static inline void
ext2_inode_set_gid(struct ext2_inode *in, uint32_t gid)
{
	in->i_gid = (uint16_t)(gid & 0xFFFFu);
	in->i_gid_high = (uint16_t)(gid >> 16);
}

#endif /* _MISCFS_EXT2_FORMAT_H_ */
