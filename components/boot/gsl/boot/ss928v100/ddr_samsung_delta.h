/*
 * Samsung K4UBE3D4AB-MGCL support, selected at compile time with
 * DDR_SAMSUNG_8G (see main.c). The samsung table is encoded as a delta
 * of the shipped hg Cfg_Param table (diffed out-of-band from the two
 * full .reg files): 17 replacements below, all of them DDR registers,
 * so the patched table ends at the same hg terminator. The table is
 * rebuilt whole into spare sram at boot; a full second table compiled
 * in pushed the gsl code area past the rom budget and the image was
 * refused (E7D6 boot loop).
 */

/* the table is rebuilt in place, on top of the cfg_param copy the rom
 * made in sram: the replacements cover entries the hg table already
 * has - same address, same bytes the stock flow reads its tables from.
 *
 * the samsung .reg export also carries the eMMC-variant ioconfig
 * section the hg table deliberately omits: 12 entries muxing the
 * 0x10230000-0x2c pads to mmc0 plus the TF entries (byte-identical to
 * the hg ones, only relocated). init_registers() walks the table blind
 * with no medium knowledge, so on a SPI NOR boot those mmc0 writes
 * steal the pads shared with FMC before the u-boot payload is read and
 * the board dies silently before the banner. the bootrom muxes the
 * boot medium pads itself (the hg table never carried the mmc0 entries
 * and boots eMMC everywhere), so the ioconfig section is dropped here
 * and only the DDR registers are patched - identical behavior on both
 * boot media. */

static const unsigned int samsung_patches[][5] = {
	/* index, reg_addr, value, delay, attr */
	{ 27, 0x11020094, 0x00270371, 0x00000000, 0x000000fd },
	{ 29, 0x1102009c, 0x00270371, 0x00000000, 0x000000fd },
	{ 31, 0x110200a4, 0xf7fffffc, 0x00000000, 0x000000fd },
	{ 63, 0x11148050, 0x00100218, 0x00000000, 0x000000fd },
	{ 64, 0x11148060, 0x00000152, 0x00000000, 0x000000fd },
	{ 65, 0x11148064, 0x00000152, 0x00000000, 0x000000fd },
	{ 85, 0x11149050, 0x00100218, 0x00000000, 0x000000fd },
	{ 86, 0x11149060, 0x00000152, 0x00000000, 0x000000fd },
	{ 87, 0x11149064, 0x00000152, 0x00000000, 0x000000fd },
	{ 107, 0x1114a050, 0x00100218, 0x00000000, 0x000000fd },
	{ 108, 0x1114a060, 0x00000152, 0x00000000, 0x000000fd },
	{ 109, 0x1114a064, 0x00000152, 0x00000000, 0x000000fd },
	{ 129, 0x1114b050, 0x00100218, 0x00000000, 0x000000fd },
	{ 130, 0x1114b060, 0x00000152, 0x00000000, 0x000000fd },
	{ 131, 0x1114b064, 0x00000152, 0x00000000, 0x000000fd },
	{ 576, 0x111508e0, 0x1401319e, 0x00000000, 0x000000fd },
	{ 598, 0x111528e0, 0x1401319e, 0x00000000, 0x000000fd },
};

/* apply the samsung replacements on top of the hg table the rom copied
 * to sram; hands the same base back for init_registers() to walk */
static unsigned int samsung_table_stage(unsigned int hg_base)
{
	volatile unsigned int *dst =
		(volatile unsigned int *)(unsigned long)hg_base;
	unsigned int i, j;

	for (i = 0; i < sizeof(samsung_patches) / sizeof(samsung_patches[0]);
	     i++)
		for (j = 0; j < 4; j++)
			dst[samsung_patches[i][0] * 4 + j] =
				samsung_patches[i][1 + j];

	return hg_base;
}
