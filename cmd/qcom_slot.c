// SPDX-License-Identifier: GPL-2.0+
/*
 * Mark a boot slot as working for Qualcomm's Android bootloader
 *
 * The bootloader counts the starts of a slot down and leaves the slot after
 * the last one, unless the system it started marks the slot as successful.
 * It keeps this in the attributes of the partition boot_a or boot_b.
 */

#include <blk.h>
#include <command.h>
#include <malloc.h>
#include <memalign.h>
#include <part.h>
#include <part_efi.h>
#include <u-boot/crc.h>
#include <linux/bitops.h>

#define SLOT_ACTIVE	BIT_ULL(50)
#define SLOT_SUCCESSFUL	BIT_ULL(54)
#define SLOT_UNBOOTABLE	BIT_ULL(55)

#define MAX_ENTRIES	256

struct gpt_copy {
	gpt_header *head;	/* one block */
	gpt_entry *entries;
	lbaint_t head_lba;
	lbaint_t entry_lba;
	lbaint_t blocks;	/* of the entries */
	u32 count;
	gpt_entry *boot;	/* the partition of the slot */
};

static u32 header_crc(const gpt_header *head)
{
	gpt_header h = *head;

	h.header_crc32 = 0;
	return crc32(0, (const u8 *)&h, sizeof(h));
}

static bool is_name(const gpt_entry *e, const char *name)
{
	int i;

	for (i = 0; i < PARTNAME_SZ; i++) {
		if (le16_to_cpu(e->partition_name[i]) != (u8)name[i])
			return false;
		if (!name[i])
			return true;
	}
	return false;
}

/* Read one copy of the table. Anything unusual is an error: this code writes. */
static int read_copy(struct blk_desc *desc, lbaint_t lba, const char *name,
		     struct gpt_copy *c)
{
	u32 size, i;

	c->head_lba = lba;
	c->head = malloc_cache_aligned(desc->blksz);
	if (!c->head)
		return -ENOMEM;
	if (blk_dread(desc, lba, 1, c->head) != 1)
		return -EIO;

	if (le64_to_cpu(c->head->signature) != GPT_HEADER_SIGNATURE_UBOOT ||
	    le32_to_cpu(c->head->header_size) != sizeof(gpt_header) ||
	    le32_to_cpu(c->head->header_crc32) != header_crc(c->head) ||
	    le64_to_cpu(c->head->my_lba) != lba ||
	    le32_to_cpu(c->head->sizeof_partition_entry) != sizeof(gpt_entry))
		return -EINVAL;

	c->count = le32_to_cpu(c->head->num_partition_entries);
	if (!c->count || c->count > MAX_ENTRIES)
		return -EINVAL;

	size = c->count * sizeof(gpt_entry);
	c->blocks = DIV_ROUND_UP(size, desc->blksz);
	c->entry_lba = le64_to_cpu(c->head->partition_entry_lba);
	if (c->entry_lba >= desc->lba || c->blocks > desc->lba - c->entry_lba)
		return -EINVAL;

	c->entries = malloc_cache_aligned(c->blocks * desc->blksz);
	if (!c->entries)
		return -ENOMEM;
	if (blk_dread(desc, c->entry_lba, c->blocks, c->entries) != c->blocks)
		return -EIO;
	if (crc32(0, (const u8 *)c->entries, size) !=
	    le32_to_cpu(c->head->partition_entry_array_crc32))
		return -EINVAL;

	for (i = 0; i < c->count; i++) {
		if (!is_name(&c->entries[i], name))
			continue;
		if (c->boot)
			return -EINVAL;
		c->boot = &c->entries[i];
	}
	return c->boot ? 0 : -ENOENT;
}

static int write_block(struct blk_desc *desc, lbaint_t lba, const void *data)
{
	u8 *check = malloc_cache_aligned(desc->blksz);
	int ret = -EIO;

	if (!check)
		return -ENOMEM;
	if (blk_dwrite(desc, lba, 1, data) == 1 &&
	    blk_dread(desc, lba, 1, check) == 1 &&
	    !memcmp(check, data, desc->blksz))
		ret = 0;
	free(check);
	return ret;
}

static int write_entry(struct blk_desc *desc, const struct gpt_copy *c)
{
	lbaint_t block = ((u8 *)c->boot - (u8 *)c->entries) / desc->blksz;

	return write_block(desc, c->entry_lba + block,
			   (u8 *)c->entries + block * desc->blksz);
}

static void mark(struct gpt_copy *c)
{
	c->boot->attributes.raw |= cpu_to_le64(SLOT_SUCCESSFUL);
	c->head->partition_entry_array_crc32 =
		cpu_to_le32(crc32(0, (const u8 *)c->entries,
				  c->count * sizeof(gpt_entry)));
	c->head->header_crc32 = cpu_to_le32(header_crc(c->head));
}

/*
 * The header of the backup can use the entries of the main table, as on the
 * Pixel 3a, or have its own. In this order one header always agrees with its
 * entries, whenever the power goes.
 */
static int write_mark(struct blk_desc *desc, struct gpt_copy *main_table,
		      struct gpt_copy *backup)
{
	int ret;

	mark(main_table);
	mark(backup);

	ret = write_block(desc, backup->head_lba, backup->head);
	if (!ret && backup->entry_lba != main_table->entry_lba)
		ret = write_entry(desc, backup);
	if (!ret)
		ret = write_entry(desc, main_table);
	if (!ret)
		ret = write_block(desc, main_table->head_lba, main_table->head);
	return ret;
}

static int slot_successful(struct blk_desc *desc, char slot)
{
	struct gpt_copy copy[2] = {};	/* the main table and its backup */
	const char name[] = { 'b', 'o', 'o', 't', '_', slot, 0 };
	u64 attributes;
	int ret, i;

	ret = read_copy(desc, GPT_PRIMARY_PARTITION_TABLE_LBA, name, &copy[0]);
	if (!ret)
		ret = read_copy(desc, le64_to_cpu(copy[0].head->alternate_lba),
				name, &copy[1]);
	if (ret) {
		printf("slot %c: a partition table cannot be used (%d)\n",
		       slot, ret);
		goto out;
	}

	/* Both copies have to mean the same partition */
	if (copy[0].head_lba == copy[1].head_lba ||
	    copy[0].count != copy[1].count ||
	    memcmp(&copy[0].boot->unique_partition_guid,
		   &copy[1].boot->unique_partition_guid, sizeof(efi_guid_t)) ||
	    copy[0].boot->starting_lba != copy[1].boot->starting_lba ||
	    copy[0].boot->ending_lba != copy[1].boot->ending_lba) {
		printf("slot %c: the partition tables differ\n", slot);
		ret = -EINVAL;
		goto out;
	}

	attributes = le64_to_cpu(copy[0].boot->attributes.raw);
	if (!(attributes & SLOT_ACTIVE) || (attributes & SLOT_UNBOOTABLE)) {
		printf("slot %c is not the active one, left as it is\n", slot);
		goto out;
	}

	if (attributes & le64_to_cpu(copy[1].boot->attributes.raw) &
	    SLOT_SUCCESSFUL)
		goto out;

	ret = write_mark(desc, &copy[0], &copy[1]);
	if (ret)
		printf("slot %c: writing the mark failed (%d)\n", slot, ret);
	else
		printf("slot %c: marked as working\n", slot);

out:
	for (i = 0; i < 2; i++) {
		free(copy[i].entries);
		free(copy[i].head);
	}
	return ret;
}

static int do_slot_ok(struct cmd_tbl *cmdtp, int flag, int argc,
		      char *const argv[])
{
	struct blk_desc *desc;

	if (argc != 4 || (strcmp(argv[3], "a") && strcmp(argv[3], "b")))
		return CMD_RET_USAGE;
	if (blk_get_device_by_str(argv[1], argv[2], &desc) < 0)
		return CMD_RET_FAILURE;

	return slot_successful(desc, argv[3][0]) ? CMD_RET_FAILURE :
						  CMD_RET_SUCCESS;
}

U_BOOT_CMD(slot_ok, 4, 0, do_slot_ok,
	   "mark an Android boot slot as working",
	   "<interface> <dev> a|b\n"
	   "    - keep Qualcomm's bootloader from leaving the slot. Does nothing\n"
	   "      if the slot is not the active one or already marked"
);
