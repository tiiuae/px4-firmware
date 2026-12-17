/* Exercise actual PHY initialization and reset failure propagation. */
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <unistd.h>
#include <nuttx/net/phy/rtl8211f.h>

static unsigned fault, id_reads, page_writes, waits, page;

int usleep(useconds_t duration)
{
  assert(duration == 1000);
  ++waits;
  return 0;
}

static int read_phy(int bus, uint8_t address, uint8_t reg, uint16_t *value)
{
  assert(bus == 4 && address == 7 && page == 0);
  if (reg == MII_MCR)
    {
      if (fault == 2) { return -ENXIO; }
      *value = fault == 3 ? MII_MCR_RESET : 0;
    }
  else
    {
      assert(reg == MII_PHYID2);
      ++id_reads;
      *value = 0xc916;
    }

  return 0;
}

static int write_phy(int bus, uint8_t address, uint8_t reg, uint16_t value)
{
  assert(bus == 4 && address == 7);
  if (reg == GMII_RTL8211F_PAGSR)
    {
      assert(value == 0);
      page = value;
      ++page_writes;
      return 0;
    }

  assert(reg == MII_MCR && value == MII_MCR_RESET);
  return fault == 1 ? -EIO : 0;
}

int main(void)
{
  const struct phy_desc_s desc = {.address_lo = 7, .name = "RTL8211FDI"};
  const struct mdio_ops_s ops = {.read = read_phy, .write = write_phy};
  const int expected[] = {0, -EIO, -ENXIO, -ETIMEDOUT};
  for (fault = 0; fault < sizeof(expected) / sizeof(expected[0]); ++fault)
    {
      page = 0xa43;
      id_reads = page_writes = waits = 0;
      assert(g_rtl8211f_phy_ops.phyinit(&desc, &ops, 4) == expected[fault]);
      assert(id_reads == (fault == 0 ? 1u : 0u));
      assert(page == 0);
      assert(page_writes == 2);
      assert(waits == (fault == 3 ? RTL8211F_RESET_TIMEOUT_MS : 0u));
    }
}
