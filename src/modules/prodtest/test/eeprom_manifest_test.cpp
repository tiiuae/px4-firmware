// Compile normal-firmware manifests without any prodtest include directory.
#include <px4_platform_common/px4_manifest.h>
#include "eeprom_layout.h"
#include <assert.h>
#include <string.h>

#if defined(CONFIG_MODULES_PRODTEST) || defined(PRODTEST_EEPROM_TEST_PATH) || defined(PRODTEST_EEPROM_TEST_PAGES)
#error Normal firmware must not import production-test policy
#endif

static_assert(CONFIG_AT24XX_SIZE == TEST_EEPROM_NATIVE_KBIT, "Unexpected native EEPROM capacity");

int main()
{
	const px4_mft_s *manifest = board_get_manifest();
	assert(manifest && manifest->nmft == 1 && manifest->mfts[0]->type == MTD);
	const auto *mtd = static_cast<const px4_mtd_manifest_t *>(manifest->mfts[0]->pmft);
	assert(mtd && mtd->nconfigs == 1);
	const auto *entry = mtd->entries[0];
	assert(entry && entry->npart == 1);
	assert(entry->partd[0].type == MTD_PARAMETERS);
	assert(strcmp(entry->partd[0].path, "/fs/mtd_params") == 0);
	assert(entry->partd[0].nblocks == BOARD_EEPROM_PHYSICAL_PAGES);
}
