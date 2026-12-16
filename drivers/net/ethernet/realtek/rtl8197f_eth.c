// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ethernet MAC driver for the Realtek RTL8197F router SoC
 *
 * The MAC is attached to port 8 of the switch core embedded in the SoC.
 * Port 0 of that core is an RGMII link to the external RTL8367RB-VB
 * switch that carries the Ethernet jacks, so the core is set up here as
 * a plain two-port bridge: frames pass between the MAC and the external
 * switch unchanged.  The external switch is driven by the rtl8365mb DSA
 * driver and inserts and removes its own CPU tag, so the MAC and the
 * switch core must leave that tag alone.
 *
 * Both the MAC port and the RGMII trunk are untagged members of a single
 * internal VLAN, so the core forwards frames in both directions without
 * adding or removing an 802.1Q header.  The eight-byte DSA tag inserted
 * and parsed by the external switch stays in the frame and reaches the
 * rtl8_4 tagger on the conduit unchanged.
 *
 * The CPU interface is a set of DMA rings that move whole frames between
 * memory and the switch core.  Register and descriptor layouts follow
 * the vendor SDK for the RTL8197F.
 */

#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/if_ether.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>

/* CPU interface registers, offsets from the "mac" resource. */
#define RTL8197F_CPUICR			0x000
#define RTL8197F_CPURPDCR(n)		(0x004 + ((n) << 2))
#define RTL8197F_CPUTPDCR(n)		(0x020 + ((n) << 2))
#define RTL8197F_CPUIIMR		0x028
#define RTL8197F_CPUIISR		0x02c
#define RTL8197F_DMA_CR0		0x03c
#define RTL8197F_DMA_CR1		0x040
#define RTL8197F_TXRINGCR		0x078
#define RTL8197F_DMA_CR4		0x0a0
#define RTL8197F_CPUICR1		0x0a4

/* CPUICR */
#define RTL8197F_TXCMD			BIT(31)
#define RTL8197F_RXCMD			BIT(30)
#define RTL8197F_TXFD			BIT(23)
/* The vendor MAC leaves the control bits at 0xC0000000, the bus burst at 128 words. */
#define RTL8197F_BUSBURST_128W		(2 << 28)
#define RTL8197F_MBUF_2048B		(4 << 24)
#define RTL8197F_CPUICR_INIT		(0xC0000000 | RTL8197F_MBUF_2048B | \
					 RTL8197F_BUSBURST_128W)

/* CPUICR1: the network bus is little-endian, frames are not byte-swapped. */
#define RTL8197F_CF_NIC_LITTLE_ENDIAN	BIT(1)

/*
 * DMA_CR0 holds the FIFO fill thresholds.  Writing the bus burst size in
 * CPUICR resets the high threshold, so this register must be written
 * after CPUICR.
 */
#define RTL8197F_LOWFIFOMARK_MASK	(0xff << 8)
#define RTL8197F_HIFIFOMARK_MASK	(0xff << 0)
#define RTL8197F_FIFOMARK		((0xa0 << 8) | 0xa0)

/* CPUIIMR: interrupt mask.  The bits differ from the CPUIISR layout. */
#define RTL8197F_LINK_CHANGE_IE		BIT(31)
#define RTL8197F_PKTHDR_RUNOUT_IE	(0x3f << 17)
#define RTL8197F_TX_ALL_DONE_IE		(BIT(1) | BIT(2) | BIT(12) | BIT(13))
#define RTL8197F_RX_DONE_IE		(0x3f << 3)

#define RTL8197F_IIMR_RX_BITS		(RTL8197F_RX_DONE_IE | \
					 RTL8197F_PKTHDR_RUNOUT_IE)
#define RTL8197F_IIMR_NORMAL		(RTL8197F_IIMR_RX_BITS | \
					 RTL8197F_TX_ALL_DONE_IE | \
					 RTL8197F_LINK_CHANGE_IE)

/* CPUIISR: interrupt status, cleared by writing ones. */
#define RTL8197F_LINK_CHANGE_IP	BIT(31)
#define RTL8197F_PKTHDR_RUNOUT_IP	(0x3f << 17)
#define RTL8197F_MBUF_RUNOUT_IP		BIT(16)
#define RTL8197F_TX_DONE_IP		(0x03 << 9)
#define RTL8197F_RX_DONE_IP		(0x3f << 3)
#define RTL8197F_TX_ALL_DONE_IP		(BIT(1) | BIT(2) | BIT(12) | BIT(13))

/* Descriptor bits, common to the receive and transmit layouts. */
#define RTL8197F_DESC_OWN		BIT(0)
#define RTL8197F_DESC_EOR		BIT(1)

/* Receive descriptor. */
#define RTL8197F_RX_LS			BIT(2)
#define RTL8197F_RX_FS			BIT(3)
#define RTL8197F_RX_CRC_ERR		BIT(4)
#define RTL8197F_RX_FAE			BIT(5)
#define RTL8197F_RX_EXTSIZE_SHIFT	16
#define RTL8197F_RX_LEN_MASK		GENMASK(13, 0)

/* Transmit descriptor. */
#define RTL8197F_TX_LS			BIT(2)
#define RTL8197F_TX_FS			BIT(3)
#define RTL8197F_TX_PHLEN_SHIFT		6
#define RTL8197F_TX_PHLEN_MASK		GENMASK(22, 6)
#define RTL8197F_TX_MLEN_SHIFT		15
#define RTL8197F_TX_MLEN_MASK		GENMASK(31, 15)
#define RTL8197F_TX_VID_MASK		GENMASK(11, 0)
#define RTL8197F_TX_DP_SHIFT		24
#define RTL8197F_TX_DP_MASK		GENMASK(30, 24)
#define RTL8197F_TX_EXTSPA_SHIFT	30
#define RTL8197F_TX_EXTSPA_CPU		0

/*
 * Destination port mask.  Only port 0 of the switch core is wired to the
 * external switch; all forwarding decisions beyond it are made there from
 * the DSA CPU tag.
 */
#define RTL8197F_TX_DP_PORT0		BIT(0)

#define RTL8197F_TX_RING_EN		(BIT(0) | BIT(1))
#define RTL8197F_TX_RING0_TAIL_AWARE	BIT(0)

/* Switch core registers, offsets from the optional "switch" resource. */
#define RTL8197F_SW_ALE			0x4400
#define RTL8197F_SW_SWTCR0		(RTL8197F_SW_ALE + 0x18)
#define RTL8197F_SW_PCRP(n)		(0x4104 + ((n) << 2))
#define RTL8197F_SW_PVCR(n)		(0x4a08 + ((n) << 2))
#define RTL8197F_SW_PVID_MASK		GENMASK(11, 0)
#define RTL8197F_SW_TACI		0x4d00
#define RTL8197F_SW_SWTACR		(RTL8197F_SW_TACI + 0x00)
#define RTL8197F_SW_SWTAA		(RTL8197F_SW_TACI + 0x08)
#define RTL8197F_SW_TCR(n)		(RTL8197F_SW_TACI + 0x20 + \
					 ((n) << 2))

/* Table access bits and the address of the table window. */
#define RTL8197F_SW_ACTION_START	1
#define RTL8197F_SW_ACTION_DONE		0
#define RTL8197F_SW_ACTION_MASK		0x3
#define RTL8197F_SW_CMD_FORCE		BIT(3)
#define RTL8197F_SW_EN_STOP_TLU		BIT(18)
#define RTL8197F_SW_STOP_TLU_READY	BIT(19)
#define RTL8197F_SW_TBL_BASE		0xbb000000
#define RTL8197F_SW_TYPE_L2_TABLE	0
#define RTL8197F_SW_TYPE_VLAN_TABLE	6
#define RTL8197F_SW_TBL_ENTRY_LEN	32

/* Length of the rtl8_4 DSA tag added by the external RTL8367RB switch. */
#define RTL8197F_DSA_TAG_LEN		8

/* Core ports wired to the outside: the CPU port and the RGMII trunk. */
#define RTL8197F_SW_CPU_PORT		8
#define RTL8197F_SW_TRUNK_PORT		0
#define RTL8197F_SW_CPU_MASK		BIT(RTL8197F_SW_CPU_PORT)

/* Core VLAN group used for the CPU port and its trunk. */
#define RTL8197F_SW_VID			9

/*
 * Both the CPU port and the RGMII trunk are untagged members of the CPU
 * group.  The switch core then forwards frames between the MAC and the
 * external switch without adding or removing an 802.1Q header, and the
 * eight-byte DSA tag of the external switch passes through untouched.
 */
#define RTL8197F_SW_TRUNK_MEMBER	(BIT(RTL8197F_SW_TRUNK_PORT) | \
					 RTL8197F_SW_CPU_MASK)
#define RTL8197F_SW_TRUNK_UNTAG		RTL8197F_SW_TRUNK_MEMBER

/* Number of transmit and receive descriptors per ring. */
#define RTL8197F_RX_RING_SIZE		128
#define RTL8197F_TX_RING_SIZE		128
#define RTL8197F_RX_BUF_SIZE		2048
#define RTL8197F_DESC_ALIGN		256
#define RTL8197F_MAX_FRAME		2000

struct rtl8197f_desc {
	__le32 opts1;
	__le32 addr;
	__le32 opts2;
	__le32 opts3;
	__le32 opts4;
	__le32 opts5;
} __packed __aligned(4);

struct rtl8197f_ring {
	struct rtl8197f_desc *desc;
	dma_addr_t dma;
	void *alloc;
	dma_addr_t alloc_dma;
	size_t alloc_size;
	struct sk_buff **skb;
	/*
	 * Receive buffers handed to the controller, see
	 * rtl8197f_rx_refill().  Only used by the receive ring.
	 */
	void *bounce;
	dma_addr_t bounce_dma;
	unsigned int size;
	unsigned int head;
	unsigned int tail;
	/* Index of the last descriptor handed to the controller. */
	unsigned int last;
};

struct rtl8197f_eth {
	struct net_device *ndev;
	struct device *dev;
	void __iomem *base;
	void __iomem *sw;
	struct napi_struct napi;
	struct rtl8197f_ring rx;
	struct rtl8197f_ring tx[2];
	/* Protects the transmit ring and its reclaim pointer. */
	spinlock_t lock;
	int irq;
};

static int rtl8197f_intsw_setup(struct rtl8197f_eth *priv);
static int rtl8197f_intsw_l2_cpu(struct rtl8197f_eth *priv, const u8 *mac,
				 u32 fid);
static inline u32 rtl8197f_sw_r(struct rtl8197f_eth *priv, unsigned int reg);

static inline u32 rtl8197f_r32(struct rtl8197f_eth *priv, unsigned int reg)
{
	return readl(priv->base + reg);
}

static inline void rtl8197f_w32(struct rtl8197f_eth *priv, u32 val,
				unsigned int reg)
{
	writel(val, priv->base + reg);
}

static inline void rtl8197f_m32(struct rtl8197f_eth *priv, u32 clear,
				u32 set, unsigned int reg)
{
	u32 val = rtl8197f_r32(priv, reg);

	val &= ~clear;
	val |= set;
	rtl8197f_w32(priv, val, reg);
}

static void rtl8197f_irq_disable_all(struct rtl8197f_eth *priv)
{
	rtl8197f_w32(priv, 0, RTL8197F_CPUIIMR);
}

/*
 * While NAPI runs, only the receive and descriptor-runout sources are
 * masked; transmit completion is handled by the same poll.
 */
static void rtl8197f_irq_mask_rx(struct rtl8197f_eth *priv)
{
	rtl8197f_m32(priv, RTL8197F_IIMR_RX_BITS | RTL8197F_TX_ALL_DONE_IE,
		     0, RTL8197F_CPUIIMR);
}

static void rtl8197f_irq_enable_rx(struct rtl8197f_eth *priv)
{
	rtl8197f_w32(priv, RTL8197F_IIMR_NORMAL, RTL8197F_CPUIIMR);
}

static irqreturn_t rtl8197f_irq(int irq, void *dev_id)
{
	struct net_device *ndev = dev_id;
	struct rtl8197f_eth *priv = netdev_priv(ndev);
	u32 status;

	status = rtl8197f_r32(priv, RTL8197F_CPUIISR);
	if (!status)
		return IRQ_NONE;

	/* The status register is cleared by writing ones. */
	rtl8197f_w32(priv, status, RTL8197F_CPUIISR);

	status &= rtl8197f_r32(priv, RTL8197F_CPUIIMR);
	if (!status)
		return IRQ_HANDLED;

	if (status & (RTL8197F_RX_DONE_IP | RTL8197F_PKTHDR_RUNOUT_IP |
		      RTL8197F_TX_ALL_DONE_IP)) {
		if (napi_schedule_prep(&priv->napi)) {
			rtl8197f_irq_mask_rx(priv);
			__napi_schedule(&priv->napi);
		}
	}

	return IRQ_HANDLED;
}

static void rtl8197f_free_ring(struct rtl8197f_eth *priv,
			       struct rtl8197f_ring *ring, bool rx)
{
	unsigned int i;

	if (ring->skb) {
		for (i = 0; i < ring->size; i++) {
			struct sk_buff *skb = ring->skb[i];

			if (!skb)
				continue;
			if (!rx)
				dma_unmap_single(priv->dev,
						 le32_to_cpu(ring->desc[i].addr),
						 skb->len, DMA_TO_DEVICE);
			dev_kfree_skb_any(skb);
		}
		kfree(ring->skb);
		ring->skb = NULL;
	}

	if (ring->bounce) {
		dma_free_coherent(priv->dev, ring->size * RTL8197F_RX_BUF_SIZE,
				  ring->bounce, ring->bounce_dma);
		ring->bounce = NULL;
	}

	if (ring->alloc) {
		dma_free_coherent(priv->dev, ring->alloc_size, ring->alloc,
				  ring->alloc_dma);
		ring->alloc = NULL;
		ring->desc = NULL;
	}
}

static int rtl8197f_alloc_ring(struct rtl8197f_eth *priv,
			       struct rtl8197f_ring *ring, unsigned int size,
			       bool rx)
{
	size_t bytes = size * sizeof(*ring->desc) + RTL8197F_DESC_ALIGN;

	ring->size = size;
	ring->head = 0;
	ring->tail = 0;
	ring->last = size - 1;

	ring->desc = dma_alloc_coherent(priv->dev, bytes, &ring->dma,
					GFP_KERNEL);
	if (!ring->desc)
		return -ENOMEM;

	ring->alloc = ring->desc;
	ring->alloc_dma = ring->dma;
	ring->alloc_size = bytes;

	/*
	 * The controller requires the ring to start on a 256-byte boundary,
	 * so keep the allocation base for the free path and hand the
	 * controller an aligned address inside it.
	 */
	if (!IS_ALIGNED(ring->dma, RTL8197F_DESC_ALIGN)) {
		unsigned int shift = ALIGN(ring->dma, RTL8197F_DESC_ALIGN) -
				     ring->dma;

		ring->desc = (void *)ring->desc + shift;
		ring->dma += shift;
	}

	if (rx) {
		ring->bounce = dma_alloc_coherent(priv->dev,
						  size * RTL8197F_RX_BUF_SIZE,
						  &ring->bounce_dma,
						  GFP_KERNEL);
		if (!ring->bounce)
			goto err_free_desc;
	} else {
		ring->skb = kcalloc(size, sizeof(*ring->skb), GFP_KERNEL);
		if (!ring->skb)
			goto err_free_desc;
	}

	return 0;

err_free_desc:
	dma_free_coherent(priv->dev, bytes, ring->alloc, ring->alloc_dma);
	ring->alloc = NULL;
	ring->desc = NULL;
	return -ENOMEM;
}

/* Hand a fresh buffer to the controller and give the descriptor back. */
static void rtl8197f_rx_refill(struct rtl8197f_eth *priv,
			       struct rtl8197f_ring *ring, unsigned int idx)
{
	struct rtl8197f_desc *desc = &ring->desc[idx];

	/*
	 * The controller writes the frame at the address in the descriptor,
	 * so that address must be the start of the buffer: a DMA mapping of
	 * skb->data is not usable because the IP alignment offset is already
	 * applied there.  Every descriptor therefore gets its own fixed slot
	 * in a bounce area, and the frame is copied into the skb afterwards.
	 */
	desc->addr = cpu_to_le32(ring->bounce_dma +
				 idx * RTL8197F_RX_BUF_SIZE);
	desc->opts2 = 0;
	desc->opts3 = 0;
	desc->opts4 = 0;
	desc->opts5 = 0;

	/*
	 * Hand the slot back to the device: invalidate any cache lines of
	 * the previous frame before the controller overwrites the buffer.
	 */
	dma_sync_single_for_device(priv->dev, ring->bounce_dma +
				   idx * RTL8197F_RX_BUF_SIZE,
				   RTL8197F_RX_BUF_SIZE, DMA_FROM_DEVICE);

	/*
	 * Publish the buffer address before the ownership bit: once the
	 * controller sees OWN, it may read the descriptor at any time.
	 */
	dma_wmb();
	desc->opts1 = cpu_to_le32(RTL8197F_DESC_OWN |
				  (idx == ring->size - 1 ?
				   RTL8197F_DESC_EOR : 0) |
				  (RTL8197F_RX_BUF_SIZE <<
				   RTL8197F_RX_EXTSIZE_SHIFT));
}

static int rtl8197f_rings_init(struct rtl8197f_eth *priv)
{
	unsigned int i, j;
	int ret;

	ret = rtl8197f_alloc_ring(priv, &priv->rx, RTL8197F_RX_RING_SIZE,
				  true);
	if (ret)
		return ret;

	for (j = 0; j < priv->rx.size; j++)
		rtl8197f_rx_refill(priv, &priv->rx, j);
	rtl8197f_w32(priv, priv->rx.dma, RTL8197F_CPURPDCR(0));

	for (i = 0; i < ARRAY_SIZE(priv->tx); i++) {
		struct rtl8197f_desc *desc;

		ret = rtl8197f_alloc_ring(priv, &priv->tx[i],
					  RTL8197F_TX_RING_SIZE, false);
		if (ret)
			goto err;

		desc = priv->tx[i].desc;
		for (j = 0; j < priv->tx[i].size; j++) {
			desc[j].opts1 = cpu_to_le32(j == priv->tx[i].size - 1 ?
						    RTL8197F_DESC_EOR : 0);
			desc[j].addr = 0;
		}
		rtl8197f_w32(priv, priv->tx[i].dma, RTL8197F_CPUTPDCR(i));
	}

	/*
	 * DMA_CR1 contains one 16-bit ring boundary per transmit ring.  Both
	 * halves have to be programmed: the second ring is enabled even
	 * though this driver never queues into it.
	 */
	rtl8197f_w32(priv,
		     (((priv->tx[0].size - 1) * sizeof(struct rtl8197f_desc)) &
		      0xffff) |
		     ((((priv->tx[1].size - 1) *
			sizeof(struct rtl8197f_desc)) & 0xffff) << 16),
		     RTL8197F_DMA_CR1);
	rtl8197f_w32(priv, RTL8197F_TX_RING0_TAIL_AWARE, RTL8197F_DMA_CR4);
	rtl8197f_m32(priv, GENMASK(3, 0), RTL8197F_TX_RING_EN,
		     RTL8197F_TXRINGCR);

	return 0;

err:
	for (i = 0; i < ARRAY_SIZE(priv->tx); i++)
		rtl8197f_free_ring(priv, &priv->tx[i], false);
	rtl8197f_free_ring(priv, &priv->rx, true);
	return ret;
}

static void rtl8197f_rings_free(struct rtl8197f_eth *priv)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(priv->tx); i++)
		rtl8197f_free_ring(priv, &priv->tx[i], false);
	rtl8197f_free_ring(priv, &priv->rx, true);
}

static int rtl8197f_rx_poll(struct rtl8197f_eth *priv, int budget)
{
	struct net_device *ndev = priv->ndev;
	struct rtl8197f_ring *ring = &priv->rx;
	unsigned int hw;
	u32 cdp;
	int done = 0;

	/*
	 * The controller keeps its own position in CPURPDCR and may resume
	 * walking the ring at a different index than the one left here.  If
	 * this driver waits on a descriptor that is still owned by the
	 * controller while a completed one sits at the controller position,
	 * the two positions have drifted apart and neither side moves.
	 */
	cdp = rtl8197f_r32(priv, RTL8197F_CPURPDCR(0));
	hw = (cdp - (u32)ring->dma) / sizeof(*ring->desc);

	if (hw < ring->size &&
	    (le32_to_cpu(ring->desc[ring->head].opts1) & RTL8197F_DESC_OWN) &&
	    !(le32_to_cpu(ring->desc[hw].opts1) & RTL8197F_DESC_OWN))
		ring->head = hw;

	while (done < budget) {
		struct rtl8197f_desc *desc = &ring->desc[ring->head];
		unsigned int next = (ring->head + 1) % ring->size;
		unsigned int len;
		u32 opts1, opts2;

		opts1 = le32_to_cpu(desc->opts1);

		/* Still owned by the controller: no more completed frames. */
		if (opts1 & RTL8197F_DESC_OWN)
			break;

		/* The controller writes the frame before clearing OWN. */
		dma_rmb();
		dma_sync_single_for_cpu(priv->dev, le32_to_cpu(desc->addr),
					RTL8197F_RX_BUF_SIZE, DMA_FROM_DEVICE);

		/*
		 * The byte count in opts2 includes the FCS that hardware
		 * appends.  The core forwards the external switch's frames
		 * unchanged, so the buffer starts with the destination address
		 * followed by the source address and the DSA tag.
		 */
		opts2 = le32_to_cpu(desc->opts2);
		len = opts2 & RTL8197F_RX_LEN_MASK;
		if (len < ETH_FCS_LEN) {
			ndev->stats.rx_errors++;
			goto next;
		}
		len -= ETH_FCS_LEN;

		if (unlikely(len > RTL8197F_RX_BUF_SIZE)) {
			ndev->stats.rx_errors++;
			goto next;
		}

		if (unlikely(!len || opts1 & (RTL8197F_RX_CRC_ERR |
					      RTL8197F_RX_FAE))) {
			ndev->stats.rx_errors++;
			if (opts1 & RTL8197F_RX_CRC_ERR)
				ndev->stats.rx_crc_errors++;
			if (opts1 & RTL8197F_RX_FAE)
				ndev->stats.rx_frame_errors++;
			goto next;
		}

		{
			struct sk_buff *skb = napi_alloc_skb(&priv->napi,
							      len +
							      NET_IP_ALIGN);
			void *slot = ring->bounce + ring->head *
				     RTL8197F_RX_BUF_SIZE;

			if (!skb) {
				ndev->stats.rx_dropped++;
				break;
			}
			skb_reserve(skb, NET_IP_ALIGN);
			skb_put_data(skb, slot, len);
			skb_reset_mac_header(skb);
			skb->protocol = eth_type_trans(skb, ndev);
			ndev->stats.rx_packets++;
			ndev->stats.rx_bytes += len;
			napi_gro_receive(&priv->napi, skb);
			done++;
		}

next:
		/* Give the descriptor back to the controller. */
		rtl8197f_rx_refill(priv, ring, ring->head);
		ring->head = next;
		rtl8197f_w32(priv, RTL8197F_PKTHDR_RUNOUT_IP, RTL8197F_CPUIISR);
	}

	return done;
}

/*
 * Release frames the controller has finished sending.  The controller
 * position is read from CPUTPDCR rather than inferred from the ownership
 * bits, which are not updated for transmit descriptors.
 */
static void rtl8197f_tx_reclaim(struct rtl8197f_eth *priv, unsigned int r,
				int budget)
{
	struct rtl8197f_ring *ring = &priv->tx[r];
	unsigned int hw;
	u32 cdp;

	/*
	 * The controller advances CPUTPDCR after it has fetched the last
	 * descriptor of a frame, so a ring holding exactly one outstanding
	 * frame reports the same position as an idle ring.  Counting a
	 * position that still has a frame attached to it would free the
	 * buffer before the controller has sent it.
	 */
	cdp = rtl8197f_r32(priv, RTL8197F_CPUTPDCR(r));
	hw = (cdp - (u32)ring->dma) / sizeof(*ring->desc);
	if (hw >= ring->size)
		return;
	if (hw == ring->last)
		hw = (hw + 1) % ring->size;

	while (ring->tail != hw) {
		struct sk_buff *skb = ring->skb[ring->tail];
		struct rtl8197f_desc *desc = &ring->desc[ring->tail];

		if (skb) {
			dma_unmap_single(priv->dev, le32_to_cpu(desc->addr),
					 skb->len, DMA_TO_DEVICE);
			priv->ndev->stats.tx_packets++;
			priv->ndev->stats.tx_bytes += skb->len;
			napi_consume_skb(skb, budget);
			ring->skb[ring->tail] = NULL;
		}

		ring->tail = (ring->tail + 1) % ring->size;
	}
}

static int rtl8197f_poll(struct napi_struct *napi, int budget)
{
	struct rtl8197f_eth *priv = container_of(napi, struct rtl8197f_eth,
						 napi);
	struct net_device *ndev = priv->ndev;
	int done;

	spin_lock_bh(&priv->lock);
	rtl8197f_tx_reclaim(priv, 0, budget);
	spin_unlock_bh(&priv->lock);

	if (netif_queue_stopped(ndev))
		netif_wake_queue(ndev);

	done = rtl8197f_rx_poll(priv, budget);

	if (done < budget && napi_complete_done(napi, done))
		rtl8197f_irq_enable_rx(priv);

	return done;
}

static netdev_tx_t rtl8197f_start_xmit(struct sk_buff *skb,
				       struct net_device *ndev)
{
	struct rtl8197f_eth *priv = netdev_priv(ndev);
	struct rtl8197f_ring *ring = &priv->tx[0];
	struct rtl8197f_desc *desc;
	unsigned int next, hwlen;
	dma_addr_t dma;
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);

	next = (ring->head + 1) % ring->size;
	if (next == ring->tail)
		rtl8197f_tx_reclaim(priv, 0, 0);
	if (next == ring->tail) {
		netif_stop_queue(ndev);
		spin_unlock_irqrestore(&priv->lock, flags);
		return NETDEV_TX_BUSY;
	}

	/*
	 * Frames on the way to the external switch carry the 8-byte rtl8_4
	 * tag, which the switch removes before forwarding to a user port.
	 * Pad the tagged frame so the untagged frame seen by the user port
	 * is still at least ETH_ZLEN bytes; short frames are dropped.
	 */
	if (skb_put_padto(skb, ETH_ZLEN + RTL8197F_DSA_TAG_LEN)) {
		/* skb_put_padto() already freed the skb */
		spin_unlock_irqrestore(&priv->lock, flags);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	hwlen = skb->len + ETH_FCS_LEN;

	dma = dma_map_single(priv->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(priv->dev, dma)) {
		spin_unlock_irqrestore(&priv->lock, flags);
		dev_kfree_skb_any(skb);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	desc = &ring->desc[ring->head];
	memset(desc, 0, sizeof(*desc));

	desc->addr = cpu_to_le32(dma);
	desc->opts2 = cpu_to_le32((hwlen << RTL8197F_TX_MLEN_SHIFT) &
				  RTL8197F_TX_MLEN_MASK);
	/*
	 * The core switches the frame into the VLAN group of port 0: the
	 * destination mask is internal port 0 only, and the VLAN id travels
	 * in the descriptor.  Port 0 is untagged in that group, so the frame
	 * reaches the external switch with its DSA tag untouched.
	 */
	desc->opts3 = cpu_to_le32(RTL8197F_SW_VID & RTL8197F_TX_VID_MASK);
	desc->opts4 = cpu_to_le32((RTL8197F_TX_DP_PORT0 <<
				   RTL8197F_TX_DP_SHIFT) &
				  RTL8197F_TX_DP_MASK);
	desc->opts5 = cpu_to_le32(RTL8197F_TX_EXTSPA_CPU <<
				  RTL8197F_TX_EXTSPA_SHIFT);
	ring->skb[ring->head] = skb;

	/* Address and length must be visible before the controller sees OWN. */
	dma_wmb();
	desc->opts1 = cpu_to_le32(RTL8197F_DESC_OWN |
				  (ring->head == ring->size - 1 ?
				   RTL8197F_DESC_EOR : 0) |
				  RTL8197F_TX_FS | RTL8197F_TX_LS |
				  ((hwlen << RTL8197F_TX_PHLEN_SHIFT) &
				   RTL8197F_TX_PHLEN_MASK));

	ring->head = next;
	ring->last = ring->head == 0 ? ring->size - 1 : ring->head - 1;

	/* Tell the controller that a new descriptor is available. */
	rtl8197f_m32(priv, 0, RTL8197F_TXFD, RTL8197F_CPUICR);

	spin_unlock_irqrestore(&priv->lock, flags);

	return NETDEV_TX_OK;
}

static void rtl8197f_hw_init(struct rtl8197f_eth *priv)
{
	/*
	 * Reset the interface, then set the bus burst size and the mbuf
	 * size.  The FIFO thresholds must follow CPUICR because changing
	 * the burst size resets the high threshold.
	 */
	rtl8197f_w32(priv, 0, RTL8197F_CPUICR);
	rtl8197f_w32(priv, RTL8197F_CPUICR_INIT, RTL8197F_CPUICR);
	rtl8197f_m32(priv, RTL8197F_LOWFIFOMARK_MASK |
		     RTL8197F_HIFIFOMARK_MASK, RTL8197F_FIFOMARK,
		     RTL8197F_DMA_CR0);

	/* Without this the frame is byte-swapped inside every word. */
	rtl8197f_m32(priv, 0, RTL8197F_CF_NIC_LITTLE_ENDIAN,
		     RTL8197F_CPUICR1);
}

static int rtl8197f_open(struct net_device *ndev)
{
	struct rtl8197f_eth *priv = netdev_priv(ndev);
	int ret;

	rtl8197f_irq_disable_all(priv);
	rtl8197f_w32(priv, 0xffffffff, RTL8197F_CPUIISR);

	ret = request_irq(priv->irq, rtl8197f_irq, 0, ndev->name, ndev);
	if (ret) {
		netdev_err(ndev, "cannot request IRQ %d\n", priv->irq);
		return ret;
	}

	rtl8197f_hw_init(priv);

	ret = rtl8197f_rings_init(priv);
	if (ret) {
		netdev_err(ndev, "cannot allocate descriptor rings\n");
		goto err_irq;
	}

	napi_enable(&priv->napi);

	ret = rtl8197f_intsw_setup(priv);
	if (ret) {
		netdev_err(ndev, "cannot configure the switch core\n");
		goto err_napi;
	}

	rtl8197f_m32(priv, 0, RTL8197F_TXCMD | RTL8197F_RXCMD,
		     RTL8197F_CPUICR);
	rtl8197f_irq_enable_rx(priv);

	netif_carrier_on(ndev);
	netif_start_queue(ndev);

	return 0;

err_napi:
	napi_disable(&priv->napi);
	rtl8197f_rings_free(priv);
err_irq:
	free_irq(priv->irq, ndev);
	return ret;
}

static int rtl8197f_stop(struct net_device *ndev)
{
	struct rtl8197f_eth *priv = netdev_priv(ndev);

	netif_stop_queue(ndev);
	netif_carrier_off(ndev);

	rtl8197f_irq_disable_all(priv);
	rtl8197f_m32(priv, RTL8197F_TXCMD | RTL8197F_RXCMD, 0,
		     RTL8197F_CPUICR);

	napi_disable(&priv->napi);
	free_irq(priv->irq, ndev);
	rtl8197f_rings_free(priv);

	return 0;
}

static int rtl8197f_set_mac_address(struct net_device *ndev, void *p)
{
	struct rtl8197f_eth *priv = netdev_priv(ndev);
	struct sockaddr *addr = p;
	int ret;

	if (!is_valid_ether_addr(addr->sa_data))
		return -EADDRNOTAVAIL;

	eth_hw_addr_set(ndev, addr->sa_data);

	if (!netif_running(ndev))
		return 0;

	/*
	 * The switch core holds a static entry that steers the old address
	 * to the CPU port.  Frames for the new address would be learned on
	 * the trunk instead, so install an entry for it as well.
	 */
	ret = rtl8197f_intsw_l2_cpu(priv, ndev->dev_addr, 0);
	if (ret)
		netdev_err(ndev, "cannot update the switch address table\n");

	return ret;
}

static const struct net_device_ops rtl8197f_netdev_ops = {
	.ndo_open		= rtl8197f_open,
	.ndo_stop		= rtl8197f_stop,
	.ndo_start_xmit		= rtl8197f_start_xmit,
	.ndo_set_mac_address	= rtl8197f_set_mac_address,
};

static inline u32 rtl8197f_sw_r(struct rtl8197f_eth *priv, unsigned int reg)
{
	return readl(priv->sw + reg);
}

static inline void rtl8197f_sw_w(struct rtl8197f_eth *priv, u32 val,
				 unsigned int reg)
{
	writel(val, priv->sw + reg);
}

/*
 * Write one entry of the switch tables.  The lookup engine has to be
 * stopped before the staging registers and the address register are
 * touched, and the command bit is polled until the engine finishes.
 */
static int rtl8197f_intsw_tbl_write(struct rtl8197f_eth *priv, u32 addr,
				    const u32 *entry)
{
	u32 val;
	int ret, i;

	rtl8197f_sw_w(priv, rtl8197f_sw_r(priv, RTL8197F_SW_SWTCR0) |
		      RTL8197F_SW_EN_STOP_TLU, RTL8197F_SW_SWTCR0);
	ret = readl_poll_timeout(priv->sw + RTL8197F_SW_SWTCR0, val,
				 val & RTL8197F_SW_STOP_TLU_READY, 10, 1000);
	if (ret)
		goto out;

	for (i = 0; i < 8; i++)
		rtl8197f_sw_w(priv, entry[i], RTL8197F_SW_TCR(i));

	rtl8197f_sw_w(priv, addr, RTL8197F_SW_SWTAA);

	/*
	 * The command bits are write-only; wait for the action field to
	 * return to the done state before releasing the lookup engine.
	 */
	rtl8197f_sw_w(priv, RTL8197F_SW_ACTION_START | RTL8197F_SW_CMD_FORCE,
		      RTL8197F_SW_SWTACR);
	ret = readl_poll_timeout(priv->sw + RTL8197F_SW_SWTACR, val,
				 (val & RTL8197F_SW_ACTION_MASK) ==
				 RTL8197F_SW_ACTION_DONE, 10, 1000);
out:
	rtl8197f_sw_w(priv, rtl8197f_sw_r(priv, RTL8197F_SW_SWTCR0) &
		      ~RTL8197F_SW_EN_STOP_TLU, RTL8197F_SW_SWTCR0);
	return ret;
}

static int rtl8197f_intsw_vlan_write(struct rtl8197f_eth *priv, u16 vid,
				     u32 member, u32 untag, u32 fid)
{
	u32 entry[8] = { 0 };

	/*
	 * Word 0 of a VLAN table entry: member ports 0..5 in bits 0..5,
	 * ports 6..8 in bits 6..8, the same split for the untagged mask,
	 * then the filtering database id.
	 */
	entry[0] = (member & 0x3f) |
		   (((member >> 6) & 0x7) << 6) |
		   ((untag & 0x3f) << 9) |
		   (((untag >> 6) & 0x7) << 15) |
		   ((fid & 0x3) << 18);

	return rtl8197f_intsw_tbl_write(priv,
			RTL8197F_SW_TBL_BASE +
			(RTL8197F_SW_TYPE_VLAN_TABLE << 16) +
			vid * RTL8197F_SW_TBL_ENTRY_LEN, entry);
}

/*
 * Install a static address table entry that sends frames for the local
 * MAC address to the CPU port.
 *
 * Without it the core learns the router address on the RGMII trunk as
 * soon as the first frame is transmitted, and unicast frames addressed
 * to the router stop being copied to port 8.
 */
static int rtl8197f_intsw_l2_cpu(struct rtl8197f_eth *priv, const u8 *mac,
				 u32 fid)
{
	static const u8 fid_hash[4] = { 0x00, 0x0f, 0xf0, 0xff };
	u32 entry[8] = { 0 };
	u32 row;

	row = (mac[0] ^ mac[1] ^ mac[2] ^ mac[3] ^ mac[4] ^ mac[5] ^
	       fid_hash[fid & 0x3]) & 0xff;

	entry[0] = (u32)mac[1] << 24 | (u32)mac[2] << 16 |
		   (u32)mac[3] << 8 | mac[4];
	/*
	 * Member mask 0 with the CPU port (8) in the extended member field,
	 * the to-CPU flag and the static entry flag set, and the entry
	 * marked valid for the same filtering database as the port VLANs.
	 */
	entry[1] = mac[0] | (0x4 << 14) | BIT(17) | BIT(18) |
		   (3 << 19) | BIT(22) | ((fid & 0x3) << 23) | BIT(25);

	return rtl8197f_intsw_tbl_write(priv,
			RTL8197F_SW_TBL_BASE +
			(RTL8197F_SW_TYPE_L2_TABLE << 16) +
			(row << 2) * RTL8197F_SW_TBL_ENTRY_LEN, entry);
}

/* Default VLAN of a port; one 12-bit VID per port, two ports per register. */
static void rtl8197f_intsw_pvid(struct rtl8197f_eth *priv, unsigned int port,
				u16 vid)
{
	unsigned int shift = (port & 1) ? 16 : 0;
	u32 val = rtl8197f_sw_r(priv, RTL8197F_SW_PVCR(port >> 1));

	val &= ~(RTL8197F_SW_PVID_MASK << shift);
	val |= ((u32)vid & RTL8197F_SW_PVID_MASK) << shift;
	rtl8197f_sw_w(priv, val, RTL8197F_SW_PVCR(port >> 1));
}

/*
 * Set up the switch core as a two-port bridge between the MAC (port 8)
 * and the RGMII trunk to the external switch (port 0).
 *
 * The external RTL8367RB runs in CPU-tag mode: its 8-byte rtl8_4 tag
 * (EtherType 0x8899 right after the source MAC) carries the source port
 * on receive and the destination port mask on transmit.  The switch core
 * only has to forward those frames between port 0 and port 8 unchanged,
 * so both ports are untagged members of one VLAN with the same PVID and
 * the CPU-tag bits in P0GMIICR stay clear.  Bit 25 would strip the first
 * four bytes of the tag on receive, leaving an invalid EtherType.
 */
static int rtl8197f_intsw_setup(struct rtl8197f_eth *priv)
{
	static const struct {
		unsigned int port;
		u32 value;
	} pcrp[] = {
		{ 0, 0x16972039 },	/* RGMII to the external switch */
		{ 1, 0x447f0039 },
		{ 2, 0x487f0039 },
		{ 3, 0x4c7f0039 },
		{ 4, 0x507f0039 },
		{ 6, 0x187f0038 },
		{ 7, 0x1c7f0038 },
		{ 8, 0x207f0038 },	/* CPU port */
	};
	unsigned int i;
	int ret;

	/*
	 * Global settings normally programmed by the bootloader.  A port
	 * mask of zero means "forward nowhere", which is what a freshly
	 * reset core has, so these values are required for any traffic.
	 */
	rtl8197f_sw_w(priv, 0x8500ffff, 0x4004);
	rtl8197f_sw_w(priv, 0x00000001, 0x4100);
	/*
	 * P0GMIICR: both CPU-tag bits stay clear, so the core does not
	 * touch the external switch's 8-byte rtl8_4 tag.  Router mode
	 * (MACCR1) stays off as well.
	 */
	rtl8197f_sw_w(priv, 0x00037d57, 0x414c);
	rtl8197f_sw_w(priv, 0x00000001, 0x4204);
	rtl8197f_sw_w(priv, 0x03007f7f, 0x4234);
	rtl8197f_sw_w(priv, 0x00200000, 0x4300);
	rtl8197f_sw_w(priv, 0x00000003, 0x4428);
	rtl8197f_sw_w(priv, 0x00001249, 0x4754);

	for (i = 0; i < ARRAY_SIZE(pcrp); i++)
		rtl8197f_sw_w(priv, pcrp[i].value,
			      RTL8197F_SW_PCRP(pcrp[i].port));

	ret = rtl8197f_intsw_vlan_write(priv, RTL8197F_SW_VID,
					RTL8197F_SW_TRUNK_MEMBER,
					RTL8197F_SW_TRUNK_UNTAG, 0);
	if (ret) {
		dev_err(priv->dev, "switch core VLAN write failed: %d\n", ret);
		return ret;
	}

	rtl8197f_intsw_pvid(priv, RTL8197F_SW_TRUNK_PORT, RTL8197F_SW_VID);
	rtl8197f_intsw_pvid(priv, RTL8197F_SW_CPU_PORT, RTL8197F_SW_VID);

	ret = rtl8197f_intsw_l2_cpu(priv, priv->ndev->dev_addr, 0);
	if (ret)
		goto err_l2;

	/*
	 * This register is cleared by the other writes above and must be
	 * programmed last, or the port mask ends up as zero again.
	 */
	rtl8197f_sw_w(priv, 0x4000ffff, 0x4008);

	return 0;

err_l2:
	dev_err(priv->dev, "switch core L2 write failed: %d\n", ret);
	return ret;
}

static int rtl8197f_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct net_device *ndev;
	struct rtl8197f_eth *priv;
	u8 addr[ETH_ALEN];
	int ret;

	ndev = devm_alloc_etherdev(dev, sizeof(*priv));
	if (!ndev)
		return -ENOMEM;

	priv = netdev_priv(ndev);
	priv->ndev = ndev;
	priv->dev = dev;
	SET_NETDEV_DEV(ndev, dev);
	platform_set_drvdata(pdev, ndev);
	spin_lock_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource_byname(pdev, "mac");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->sw = devm_platform_ioremap_resource_byname(pdev, "switch");
	if (IS_ERR(priv->sw))
		return PTR_ERR(priv->sw);

	priv->irq = platform_get_irq(pdev, 0);
	if (priv->irq < 0)
		return priv->irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ndev->netdev_ops = &rtl8197f_netdev_ops;
	ndev->max_mtu = RTL8197F_MAX_FRAME - ETH_HLEN - ETH_FCS_LEN;

	netif_napi_add(ndev, &priv->napi, rtl8197f_poll);

	/*
	 * The factory address in flash starts with 0x00, which cannot be
	 * used directly: the switch core keeps a stale static entry for it
	 * on another port and transmitted frames get blackholed.  Turn the
	 * flash address into a locally administered one so that it cannot
	 * match that entry.  An address taken from the device tree is left
	 * alone, it is not the one the entry was programmed for.
	 */
	ret = of_get_mac_address_nvmem(dev->of_node, addr);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (!ret) {
		if (addr[0] == 0x00)
			addr[0] = 0x02;
		eth_hw_addr_set(ndev, addr);
	} else {
		ret = of_get_ethdev_address(dev->of_node, ndev);
		if (ret || !is_valid_ether_addr(ndev->dev_addr)) {
			eth_hw_addr_random(ndev);
			dev_warn(dev, "using random MAC address\n");
		}
	}

	ret = register_netdev(ndev);
	if (ret) {
		netif_napi_del(&priv->napi);
		return ret;
	}

	netdev_info(ndev, "RTL8197F Ethernet MAC registered\n");
	return 0;
}

static void rtl8197f_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct rtl8197f_eth *priv = netdev_priv(ndev);

	unregister_netdev(ndev);
	netif_napi_del(&priv->napi);
}

static const struct of_device_id rtl8197f_eth_of_match[] = {
	{ .compatible = "realtek,rtl8197f-eth" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rtl8197f_eth_of_match);

static struct platform_driver rtl8197f_eth_driver = {
	.probe	= rtl8197f_probe,
	.remove	= rtl8197f_remove,
	.driver = {
		.name		= "rtl8197f-eth",
		.of_match_table	= rtl8197f_eth_of_match,
	},
};
module_platform_driver(rtl8197f_eth_driver);

MODULE_DESCRIPTION("Realtek RTL8197F Ethernet MAC driver");
MODULE_LICENSE("GPL");
