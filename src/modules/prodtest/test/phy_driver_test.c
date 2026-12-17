/* Exercise the actual patched diagnostic owner and switch function, with MMIO/DMA fixtures. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <time.h>
#include "hardware/imxrt_netc.h"
#include "hardware/imxrt_netc_switch.h"

#define OK 0
#define IMXRT_NETC_NENETC 2
#define IMXRT_NETC_SW0_NPORTS 4
#define IMXRT_NETC_SWITCH 1
#define PHY_TYPE_RGMII 2
#define NETC_RX_SLOTS 4
#define NETPKT_TX 0
#define NETPKT_RX 1
#define NETC_UP 2
#define NETC_FAILED 4
#define SWITCH_READY 1
#define MSEC2TICK(ms) (ms)
#define nitems(a) (sizeof(a) / sizeof((a)[0]))
#define SWREG(r) (IMXRT_SW0_BASE + (r))
#define PORTREG(p,r) (IMXRT_NETC_SW_PORT(p) + (r))
#define TXREG(p,r) ((p)->hw->si + NETC_TX_BASE(1) + (r))
#define RXREG(p,r) ((p)->hw->si + NETC_RX_BASE(0) + (r))
struct netdev_lowerhalf_s { int dummy; };
struct port_config { bool enabled; struct { unsigned address_lo; int iftype; } phy; };
struct hw { int attachment; unsigned portcount; unsigned sw_cpu_port_reg_idx; struct { int mdio; unsigned reg_idx; } ports[4]; uintptr_t si; };
struct config { struct port_config ports[4]; };
struct imxrt_netc_s {
  struct netdev_lowerhalf_s lower;
  struct hw *hw;
  struct config config;
  int state;
  unsigned txclean, txprod, rxcons;
  bool diagnostic, diagnostic_io, diagnostic_error;
};
static struct imxrt_netc_s g_netc[2];
static struct { int state; struct hw *hw; struct config *config; struct { uint8_t phyaddr; } link[4]; } g_switch;
static struct hw hardware = {1, 4, 4, {{0,0},{1,1},{2,2},{3,3}}, IMXRT_SW0_BASE};
static unsigned lock_depth, transmitted, freed, pending, page;
static unsigned phy_address;
static clock_t ticks;
static uint16_t registers[32];
static uint32_t mmio[0x19000 / 4], before[0x19000 / 4];
static bool lose, extra, io_error, mdio_error, mode_error, restore_error;
static unsigned mac_error_offset;
static bool expect_quiesced_drain;
typedef struct { uint8_t bytes[1514]; unsigned length; } netpkt_t;
static netpkt_t tx_packet, rx_packet;
static void net_lock(void) { ++lock_depth; }
static void net_unlock(void) { assert(lock_depth == 1); --lock_depth; }
static clock_t clock_systime_ticks(void) { return ticks; }
int usleep(useconds_t us) { assert(lock_depth == 0); ticks += (us + 999) / 1000; return 0; }
static void netdev_lower_carrier_off(struct netdev_lowerhalf_s *lower) { (void)lower; assert(lock_depth); }
static uint32_t getreg32(uintptr_t address) {
  assert(lock_depth && address >= IMXRT_SW0_BASE && (address - IMXRT_SW0_BASE) / 4 < nitems(mmio));
  return mmio[(address - IMXRT_SW0_BASE) / 4];
}
static void putreg32(uint32_t value, uintptr_t address) {
  assert(lock_depth);
  if (address == IMXRT_NETC_SW_MAC(3) + NETC_MAC_IFMODE) {
    assert(!(getreg32(IMXRT_NETC_SW_MAC(3) + NETC_MAC_CMD) & (NETC_MAC_TX | NETC_MAC_RX)));
  }
  if (restore_error && address == SWREG(NETC_SW_VFHTDECR2) && value == before[NETC_SW_VFHTDECR2 / 4]) { return; }
  mmio[(address - IMXRT_SW0_BASE) / 4] = value;
}
static void modifyreg32(uintptr_t address, uint32_t clear, uint32_t set) { putreg32((getreg32(address) & ~clear) | set, address); }
static int imxrt_netc_port_mode(uintptr_t port, uintptr_t mac, int mode, unsigned speed) {
  assert(mode == PHY_TYPE_RGMII);
  modifyreg32(port + NETC_PORT_POR, 0, NETC_PORT_DISABLE);
  if (mode_error) { return -EIO; }
  modifyreg32(mac + NETC_MAC_CMD, NETC_MAC_TX | NETC_MAC_RX, 0);
  if (speed) {
    assert(speed == 1000); putreg32(0x4004, mac + NETC_MAC_IFMODE);
    modifyreg32(mac + NETC_MAC_CMD, 0, NETC_MAC_TX | NETC_MAC_RX);
    modifyreg32(port + NETC_PORT_POR, NETC_PORT_DISABLE, 0);
  }
  return 0;
}
#include "switch_diagnostic.c"
static int imxrt_netc_mdio_read(int mdio, unsigned address, unsigned reg, uint16_t *value) {
  assert(lock_depth && mdio == 3 && address == phy_address);
  if (mdio_error) { return -EIO; }
  *value = reg == 31 ? page : registers[reg]; return 0;
}
static int imxrt_netc_mdio_write(int mdio, unsigned address, unsigned reg, uint16_t value) {
  assert(lock_depth && mdio == 3 && address == phy_address);
  if (mdio_error) { return -EIO; }
  if (reg == 0) {
    assert(!(getreg32(IMXRT_NETC_SW_MAC(3) + NETC_MAC_CMD) & (NETC_MAC_TX | NETC_MAC_RX)));
  }
  if (reg == 31) { page = value; } else { registers[reg] = reg == 0 ? value & ~0x200 : value; }
  return 0;
}
static void imxrt_netc_reclaim(struct netdev_lowerhalf_s *lower) {
  assert(lock_depth); (void)lower; g_netc[1].txclean = g_netc[1].txprod;
}
static int imxrt_netc_stop(struct imxrt_netc_s *priv) { assert(lock_depth); priv->state = NETC_FAILED; return 0; }
static int imxrt_netc_switch_uninitialize(void) {
  assert(lock_depth);
  for (unsigned i = 0; i <= 4; ++i) { putreg32(NETC_PORT_DISABLE, PORTREG(i, NETC_PORT_POR)); }
  g_switch.state = 0;
  return 0;
}
static netpkt_t *netpkt_alloc(struct netdev_lowerhalf_s *lower, int type) { (void)lower; assert(lock_depth && type == NETPKT_TX); return &tx_packet; }
static int netpkt_copyin(struct netdev_lowerhalf_s *lower, netpkt_t *p, const uint8_t *bytes, unsigned length, int offset) {
  (void)lower; assert(lock_depth && offset == 0); memcpy(p->bytes, bytes, length); p->length = length; return length;
}
static int netpkt_copyout(struct netdev_lowerhalf_s *lower, uint8_t *bytes, netpkt_t *p, unsigned length, int offset) {
  (void)lower; assert(lock_depth && offset == 0); memcpy(bytes, p->bytes, length); return length;
}
static unsigned netpkt_getdatalen(struct netdev_lowerhalf_s *lower, netpkt_t *p) { (void)lower; return p->length; }
static void netpkt_free(struct netdev_lowerhalf_s *lower, netpkt_t *p, int type) { (void)lower; (void)p; (void)type; assert(lock_depth); ++freed; }
static int imxrt_netc_transmit(struct netdev_lowerhalf_s *lower, netpkt_t *p) {
  (void)lower; assert(lock_depth && g_netc[1].diagnostic && g_netc[1].diagnostic_io);
  assert((getreg32(IMXRT_NETC_SW_MAC(3) + NETC_MAC_CMD) & (NETC_MAC_TX | NETC_MAC_RX)) ==
         (NETC_MAC_TX | NETC_MAC_RX));
  ++transmitted; ++g_netc[1].txprod;
  assert(getreg32(SWREG(NETC_SW_VFHTDECR0)) == ((1 << 3) | (1 << 4)));
  assert((getreg32(SWREG(NETC_SW_VFHTDECR2)) & ((3u << 27) | (7u << 24))) == ((1u << 27) | (1u << 24)));
  assert(!(getreg32(IMXRT_NETC_SW_MAC(3) + NETC_MAC_CMD) & (1u << 10)));
  if (mac_error_offset) {
    ++mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + mac_error_offset) / 4];
  }
  if (!lose) { rx_packet = *p; pending = extra ? 2 : 1; }
  return 0;
}
static netpkt_t *imxrt_netc_receive(struct netdev_lowerhalf_s *lower) {
  (void)lower; assert(lock_depth && g_netc[1].diagnostic_io);
  if (expect_quiesced_drain) {
    assert(!(getreg32(IMXRT_NETC_SW_MAC(3) + NETC_MAC_CMD) & (NETC_MAC_TX | NETC_MAC_RX)));
    if (!pending) { expect_quiesced_drain = false; }
  }
  if (io_error) { g_netc[1].diagnostic_error = true; return NULL; }
  if (!pending) { return NULL; } --pending; return &rx_packet;
}
#include "netc_diagnostic.c"

static void setup(void) {
  assert(lock_depth == 0 && g_prodtest.priv == NULL && !g_prodtest.poisoned);
  memset(g_netc, 0, sizeof(g_netc));
  for (unsigned i = 0; i < nitems(mmio); ++i) { mmio[i] = i * 4; }
  mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + NETC_MAC_CMD) / 4] =
    NETC_MAC_TXPAD | NETC_MAC_TX | NETC_MAC_RX;
  mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + NETC_MAC_IFMODE) / 4] = NETC_MAC_IF_RGMII;
  memcpy(before, mmio, sizeof(mmio));
  g_netc[1].hw = &hardware; g_netc[1].state = NETC_UP;
  for (unsigned i = 0; i < 4; ++i) { g_netc[1].config.ports[i].enabled = true; }
  g_netc[1].config.ports[3].phy.address_lo = 1;
  phy_address = 7; g_switch.link[3].phyaddr = phy_address;
  g_netc[1].config.ports[3].phy.iftype = PHY_TYPE_RGMII;
  g_switch.hw = &hardware; g_switch.config = &g_netc[1].config; g_switch.state = SWITCH_READY;
  ticks = 1; page = 0xa42; registers[0] = 0x1140;
  transmitted = freed = pending = 0;
  lose = extra = io_error = mdio_error = mode_error = restore_error = false;
  mac_error_offset = 0;
  expect_quiesced_drain = false;
}
int main(void) {
  uint32_t token, other;
  uint16_t value;
  uint8_t tx[60] = {0}, rx[60]; unsigned received;
  setup();
  /* The driver-selected address may differ from the configured scan start. */
  phy_address = 12; g_switch.link[3].phyaddr = phy_address;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  assert(imxrt_netc_prodtest_end(token, false) == 0);
  setup();
  g_switch.state = 0;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == -ENODEV && token == 0);
  assert(g_prodtest.priv == NULL && memcmp(mmio, before, sizeof(mmio)) == 0);
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 10001, &token) == -EINVAL);
  mdio_error = true;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == -EIO && token == 0);
  assert(g_prodtest.priv == NULL && !g_netc[1].diagnostic);
  assert(memcmp(mmio, before, sizeof(mmio)) == 0);
  setup();
  assert(imxrt_netc_prodtest_begin(2, 3, 1000, &token) == -EINVAL);
  assert(imxrt_netc_prodtest_begin(1, 2, 1000, &token) == -ENOTSUP);
  pending = 1; expect_quiesced_drain = true;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0 && token);
  assert(pending == 0 && !expect_quiesced_drain);
  assert(!(mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + NETC_MAC_CMD) / 4] &
           (NETC_MAC_TX | NETC_MAC_RX)));
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &other) == -EBUSY);
  assert(imxrt_netc_prodtest_write(token, 31, 0) == 0);
  assert(imxrt_netc_prodtest_write(token, 0, 0x4340) == 0);
  assert(imxrt_netc_prodtest_write(token, 0, 0x4140) == 0 && g_prodtest.count == 1);
  assert(imxrt_netc_prodtest_read(token + 1, 0, &value) == -ESTALE);
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 100) == 0);
  assert(imxrt_netc_prodtest_write(token, 0, 0x1140) == -EBUSY);
  assert(received == sizeof(tx) && transmitted == 1 && memcmp(tx, rx, sizeof(tx)) == 0);
  assert(imxrt_netc_prodtest_end(token, true) == 0);
  assert(page == 0xa42 && registers[0] == 0x1140 && !g_netc[1].diagnostic);
  assert(memcmp(mmio, before, sizeof(mmio)) == 0);

  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  assert(imxrt_netc_prodtest_write(token, 31, 0) == 0);
  assert(imxrt_netc_prodtest_write(token, 0, 0x4340) == 0);
  ticks += 1001;
  net_lock(); imxrt_netc_prodtest_watchdog(&g_netc[1]); net_unlock();
  assert(!g_netc[1].diagnostic && page == 0xa42 && registers[0] == 0x1140);
  assert(imxrt_netc_prodtest_end(token, false) == -ETIMEDOUT);
  assert(memcmp(mmio, before, sizeof(mmio)) == 0);

  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  assert(imxrt_netc_prodtest_write(token, 31, 0) == 0);
  lose = true;
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 10) == -ETIMEDOUT);
  assert(imxrt_netc_prodtest_end(token, false) == 0);
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  mode_error = true;
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 100) == -EIO);
  assert(transmitted == 0);
  mode_error = false;
  assert(imxrt_netc_prodtest_end(token, false) == 0 && !g_prodtest.poisoned);
  assert(memcmp(mmio, before, sizeof(mmio)) == 0);
  /* Match the device: 25 good frames, then a MAC FCS error with no RX DMA. */
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  for (unsigned i = 0; i < 25; ++i) {
    assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 100) == 0);
  }
  uint8_t large_tx[1514] = {0}, large_rx[1514];
  lose = true; mac_error_offset = 0x128;
  assert(imxrt_netc_prodtest_exchange(token, large_tx, large_rx, sizeof(large_tx), &received, 100) == -EILSEQ);
  assert(transmitted == 26 && received == 0);
  assert(imxrt_netc_prodtest_end(token, false) == 0 && !g_prodtest.poisoned);
  /* Historical counters survive cleanup and must not fail the next session. */
  assert(mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + 0x128) / 4] ==
         before[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + 0x128) / 4] + 1);
  lose = false; mac_error_offset = 0;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 100) == 0);
  assert(imxrt_netc_prodtest_end(token, true) == 0);
  const unsigned error_offsets[] = {0x128, 0x138, 0x158, 0x238};
  for (unsigned i = 0; i < nitems(error_offsets); ++i) {
    setup();
    /* A wrap to zero is still a new error, even with matching RX data. */
    mmio[(IMXRT_NETC_SW_MAC(3) - IMXRT_SW0_BASE + error_offsets[i]) / 4] = UINT32_MAX;
    assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
    mac_error_offset = error_offsets[i];
    assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 100) ==
           (i < 2 ? -EILSEQ : -EIO));
    assert(imxrt_netc_prodtest_end(token, false) == 0 && !g_prodtest.poisoned);
  }
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  io_error = true;
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 10) == -EIO);
  assert(imxrt_netc_prodtest_end(token, false) == -EIO && g_prodtest.poisoned);
  g_prodtest.poisoned = false;
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  extra = true;
  assert(imxrt_netc_prodtest_exchange(token, tx, rx, sizeof(tx), &received, 10) == 0);
  assert(imxrt_netc_prodtest_end(token, true) == -EBADMSG && g_prodtest.poisoned);
  g_prodtest.poisoned = false;
  setup();
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) == 0);
  restore_error = true;
  assert(imxrt_netc_prodtest_end(token, false) < 0 && g_prodtest.poisoned);
  g_prodtest.poisoned = false;
  setup(); mode_error = true;
  assert(imxrt_netc_prodtest_begin(1, 3, 1000, &token) < 0 && token == 0);
  /* Mode failure also prevents restoration, so require a reboot. */
  assert(g_prodtest.poisoned && !g_netc[1].diagnostic);
  g_prodtest.poisoned = false; /* New boot fixture. */

}
