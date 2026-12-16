// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPI NOR controller driver for the Realtek RTL8197F router SoC
 *
 * The controller is a DesignWare SSI variant wired to a single flash chip
 * select.  Commands, addresses and data are pushed through a 32 entry deep
 * FIFO and a transfer completes when the busy bit of the status register
 * clears.  Receive transfers additionally need the number of frames to be
 * programmed into the control register, because the controller keeps the
 * chip select asserted until that many frames have been clocked in.
 *
 * Only the single bit (standard SPI) mode is used here.  The controller is
 * also able to drive dual and quad lines, but those modes need the flash to
 * be put into the matching state first and are not required to boot.
 *
 * The second memory resource is a window through which the flash is mapped
 * linearly.  It is used by the boot ROM to start the SoC and is not needed
 * by this driver.
 *
 * Copyright (C) 2026 Rastral <221143537+rastral-null@users.noreply.github.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>
#include <linux/unaligned.h>

#define SHEIPA_REG_CTRLR0		0x000
#define SHEIPA_REG_CTRLR1		0x004
#define SHEIPA_REG_SSIENR		0x008
#define SHEIPA_REG_SER			0x010
#define SHEIPA_REG_BAUDR		0x014
#define SHEIPA_REG_SR			0x028
#define SHEIPA_REG_DR			0x060
#define SHEIPA_REG_FBAUDR		0x114
#define SHEIPA_REG_ADDR_LENGTH		0x118
#define SHEIPA_REG_AUTO_LENGTH		0x11c

#define SHEIPA_CTRLR0_DFS		GENMASK(3, 0)
#define SHEIPA_CTRLR0_FRF		GENMASK(5, 4)
#define SHEIPA_CTRLR0_TMOD		GENMASK(9, 8)
#define SHEIPA_CTRLR0_ADDR_CH		GENMASK(17, 16)
#define SHEIPA_CTRLR0_DATA_CH		GENMASK(19, 18)

#define SHEIPA_CTRLR0_DFS_8BIT		7
#define SHEIPA_CTRLR0_FRF_STANDARD	0
#define SHEIPA_CTRLR0_TMOD_TX		0
#define SHEIPA_CTRLR0_TMOD_RX		3

#define SHEIPA_SR_BUSY			BIT(0)

/*
 * The dummy cycle counter of the controller runs at the base clock, while
 * the value coming from the device tree is expressed in serial clock
 * cycles.  The counter is started two base clocks before the address ends.
 */
#define SHEIPA_DUMMY_BASE		2
#define SHEIPA_AUTO_LEN_DUM		GENMASK(15, 0)

#define SHEIPA_ADDR_LEN_3		3
#define SHEIPA_ADDR_LEN_4		4

/*
 * The FIFO holds 32 frames.  A receive transfer spends the first frames on
 * the command and the address, so keep the payload of a single transfer at
 * half the depth.  Transmit payloads are kept at a quarter of the depth,
 * which is what the reference implementation does.
 */
#define SHEIPA_FIFO_DEPTH		32
#define SHEIPA_MAX_READ			(SHEIPA_FIFO_DEPTH / 2 * 4)
#define SHEIPA_MAX_WRITE		(SHEIPA_FIFO_DEPTH / 4 * 4)

#define SHEIPA_XFER_TIMEOUT_US		100000
#define SHEIPA_FLASH_TIMEOUT_US		1000000

#define SPI_NOR_OP_RDSR			0x05
#define SPI_NOR_OP_WREN			0x06

/**
 * struct sheipa_spi - controller state
 * @base: register window
 * @clk: clock feeding the serial divider
 * @max_freq: rate of @clk
 * @cur_freq: serial clock currently programmed
 * @div: serial clock divider currently programmed
 */
struct sheipa_spi {
	void __iomem		*base;
	struct clk		*clk;
	u32			max_freq;
	u32			cur_freq;
	u32			div;
};

static void sheipa_write(struct sheipa_spi *spi, u32 reg, u32 val)
{
	writel(val, spi->base + reg);
}

static u32 sheipa_read(struct sheipa_spi *spi, u32 reg)
{
	return readl(spi->base + reg);
}

static void sheipa_disable(struct sheipa_spi *spi)
{
	sheipa_write(spi, SHEIPA_REG_SSIENR, 0);
}

static void sheipa_enable(struct sheipa_spi *spi)
{
	sheipa_write(spi, SHEIPA_REG_SSIENR, 1);
}

static int sheipa_wait_idle(struct sheipa_spi *spi)
{
	u32 sr;

	return readl_poll_timeout(spi->base + SHEIPA_REG_SR, sr,
				  !(sr & SHEIPA_SR_BUSY), 1,
				  SHEIPA_XFER_TIMEOUT_US);
}

/*
 * Select between the transmit and the receive flavour of the controller.
 * Both the address and the data width are forced to a single line, since
 * only standard SPI transfers are generated.
 */
static void sheipa_set_mode(struct sheipa_spi *spi, u32 tmod)
{
	u32 val = sheipa_read(spi, SHEIPA_REG_CTRLR0);

	val &= ~(SHEIPA_CTRLR0_TMOD | SHEIPA_CTRLR0_ADDR_CH |
		 SHEIPA_CTRLR0_DATA_CH);
	val |= FIELD_PREP(SHEIPA_CTRLR0_TMOD, tmod);
	sheipa_write(spi, SHEIPA_REG_CTRLR0, val);
}

static void sheipa_set_speed(struct sheipa_spi *spi, u32 speed_hz)
{
	u32 div;

	if (!speed_hz || speed_hz > spi->max_freq)
		speed_hz = spi->max_freq;

	div = DIV_ROUND_UP(spi->max_freq, speed_hz);
	div = clamp(div, 2U, 0xffffU);

	sheipa_write(spi, SHEIPA_REG_BAUDR, div);
	sheipa_write(spi, SHEIPA_REG_FBAUDR, div);

	spi->div = div;
	spi->cur_freq = spi->max_freq / div;
}

static int sheipa_set_dummy_cycles(struct sheipa_spi *spi, unsigned int cycles)
{
	u32 dum = spi->div * cycles * 2 + SHEIPA_DUMMY_BASE;
	u32 val;

	if (dum > FIELD_MAX(SHEIPA_AUTO_LEN_DUM))
		return -EINVAL;

	val = sheipa_read(spi, SHEIPA_REG_AUTO_LENGTH);
	val &= ~SHEIPA_AUTO_LEN_DUM;
	val |= dum;
	sheipa_write(spi, SHEIPA_REG_AUTO_LENGTH, val);

	return 0;
}

static void sheipa_push_data(struct sheipa_spi *spi, const u8 *buf,
			     unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4)
		writel(get_unaligned_le32(buf + i), spi->base + SHEIPA_REG_DR);
	for (; i < len; i++)
		writeb(buf[i], spi->base + SHEIPA_REG_DR);
}

static void sheipa_pull_data(struct sheipa_spi *spi, u8 *buf,
			     unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4)
		put_unaligned_le32(readl(spi->base + SHEIPA_REG_DR), buf + i);
	for (; i < len; i++)
		buf[i] = readb(spi->base + SHEIPA_REG_DR);
}

/*
 * Push the command byte followed by the address bytes.  The address length
 * register tells the controller how many of the leading frames belong to
 * the address, which it needs to place the dummy cycles correctly.
 */
static void sheipa_push_cmd_addr(struct sheipa_spi *spi, u8 opcode, u32 addr,
				 unsigned int addr_len)
{
	int i;

	sheipa_write(spi, SHEIPA_REG_ADDR_LENGTH, addr_len);
	writeb(opcode, spi->base + SHEIPA_REG_DR);
	for (i = addr_len - 1; i >= 0; i--)
		writeb((addr >> (8 * i)) & 0xff, spi->base + SHEIPA_REG_DR);
}

/* Transmit a command that carries neither an address nor data. */
static int sheipa_send_cmd(struct sheipa_spi *spi, u8 opcode)
{
	sheipa_disable(spi);
	sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_TX);
	writeb(opcode, spi->base + SHEIPA_REG_DR);
	sheipa_enable(spi);

	return sheipa_wait_idle(spi);
}

/* Receive @len bytes from a command that carries neither address nor data. */
static int sheipa_recv(struct sheipa_spi *spi, u8 opcode, unsigned int cycles,
		       u8 *buf, unsigned int len)
{
	int ret;

	sheipa_disable(spi);
	sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_RX);
	ret = sheipa_set_dummy_cycles(spi, cycles);
	if (ret)
		return ret;

	writeb(opcode, spi->base + SHEIPA_REG_DR);
	sheipa_write(spi, SHEIPA_REG_CTRLR1, len);
	sheipa_enable(spi);

	ret = sheipa_wait_idle(spi);
	if (ret)
		return ret;

	sheipa_pull_data(spi, buf, len);

	return 0;
}

/*
 * Wait until the flash has finished its internal write or erase cycle.
 * The status register is polled through the controller, so the whole
 * sequence has to stay interruptible and bounded.
 */
static int sheipa_wait_flash_ready(struct sheipa_spi *spi)
{
	u8 sr = 0xff;
	int err;
	int ret;

	ret = read_poll_timeout(sheipa_recv, err, err || !(sr & 0x1), 50,
				SHEIPA_FLASH_TIMEOUT_US, false,
				spi, SPI_NOR_OP_RDSR, 0, &sr, 1);
	if (ret)
		return ret;
	if (err)
		return err;

	return sr & 0x1 ? -ETIMEDOUT : 0;
}

static unsigned int sheipa_dummy_cycles(const struct spi_mem_op *op)
{
	if (!op->dummy.nbytes)
		return 0;

	return op->dummy.nbytes * 8 / op->dummy.buswidth;
}

static int sheipa_mem_read(struct sheipa_spi *spi, const struct spi_mem_op *op)
{
	unsigned int cycles = sheipa_dummy_cycles(op);
	unsigned int len = op->data.nbytes;
	u8 *buf = op->data.buf.in;
	u32 addr = op->addr.val;
	int ret;

	while (len) {
		unsigned int chunk = min_t(unsigned int, len, SHEIPA_MAX_READ);

		sheipa_disable(spi);
		sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_RX);
		ret = sheipa_set_dummy_cycles(spi, cycles);
		if (ret)
			return ret;

		sheipa_push_cmd_addr(spi, op->cmd.opcode, addr,
				     op->addr.nbytes);
		sheipa_write(spi, SHEIPA_REG_CTRLR1, chunk);
		sheipa_enable(spi);

		ret = sheipa_wait_idle(spi);
		if (ret)
			return ret;

		sheipa_pull_data(spi, buf, chunk);

		buf += chunk;
		addr += chunk;
		len -= chunk;
	}

	return 0;
}

static int sheipa_mem_write(struct sheipa_spi *spi, const struct spi_mem_op *op)
{
	unsigned int len = op->data.nbytes;
	const u8 *buf = op->data.buf.out;
	u32 addr = op->addr.val;
	int ret;

	while (len) {
		unsigned int chunk = min_t(unsigned int, len, SHEIPA_MAX_WRITE);

		/*
		 * A page program is limited by the FIFO depth, so a single
		 * request is split into several ones.  Each of them needs the
		 * write enable latch to be set again.
		 */
		ret = sheipa_send_cmd(spi, SPI_NOR_OP_WREN);
		if (ret)
			return ret;

		sheipa_disable(spi);
		sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_TX);
		sheipa_push_cmd_addr(spi, op->cmd.opcode, addr,
				     op->addr.nbytes);
		sheipa_push_data(spi, buf, chunk);
		sheipa_enable(spi);

		ret = sheipa_wait_idle(spi);
		if (ret)
			return ret;

		ret = sheipa_wait_flash_ready(spi);
		if (ret)
			return ret;

		buf += chunk;
		addr += chunk;
		len -= chunk;
	}

	return 0;
}

static int sheipa_mem_erase(struct sheipa_spi *spi, const struct spi_mem_op *op)
{
	int ret;

	sheipa_disable(spi);
	sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_TX);
	sheipa_push_cmd_addr(spi, op->cmd.opcode, op->addr.val,
			     op->addr.nbytes);
	sheipa_enable(spi);

	ret = sheipa_wait_idle(spi);
	if (ret)
		return ret;

	return sheipa_wait_flash_ready(spi);
}

/*
 * Write a command that carries data but no address, such as a status
 * register write.  The controller has to be told that the first frame
 * after the command is not an address byte, otherwise it holds the chip
 * select for three more frames.
 */
static int sheipa_mem_write_reg(struct sheipa_spi *spi,
				const struct spi_mem_op *op)
{
	u32 saved = sheipa_read(spi, SHEIPA_REG_ADDR_LENGTH);
	int ret;

	sheipa_disable(spi);
	sheipa_set_mode(spi, SHEIPA_CTRLR0_TMOD_TX);
	sheipa_write(spi, SHEIPA_REG_ADDR_LENGTH, 1);
	writeb(op->cmd.opcode, spi->base + SHEIPA_REG_DR);
	sheipa_push_data(spi, op->data.buf.out, op->data.nbytes);
	sheipa_enable(spi);

	ret = sheipa_wait_idle(spi);
	sheipa_write(spi, SHEIPA_REG_ADDR_LENGTH, saved);
	if (ret)
		return ret;

	return sheipa_wait_flash_ready(spi);
}

static bool sheipa_spi_supports_op(struct spi_mem *mem,
				   const struct spi_mem_op *op)
{
	if (!spi_mem_default_supports_op(mem, op))
		return false;

	if (op->cmd.buswidth != 1)
		return false;
	if (op->addr.nbytes && op->addr.buswidth != 1)
		return false;
	if (op->dummy.nbytes && op->dummy.buswidth != 1)
		return false;
	if (op->data.nbytes && op->data.buswidth != 1)
		return false;

	if (op->addr.nbytes > SHEIPA_ADDR_LEN_4 || op->dummy.nbytes > 4)
		return false;

	return true;
}

static int sheipa_spi_exec_op(struct spi_mem *mem,
			      const struct spi_mem_op *op)
{
	struct sheipa_spi *spi = spi_controller_get_devdata(mem->spi->controller);
	u32 speed_hz = mem->spi->max_speed_hz;

	if (speed_hz && speed_hz != spi->cur_freq) {
		sheipa_disable(spi);
		sheipa_set_speed(spi, speed_hz);
	}

	if (!op->addr.nbytes) {
		if (!op->data.nbytes)
			return sheipa_send_cmd(spi, op->cmd.opcode);
		if (op->data.dir == SPI_MEM_DATA_IN)
			return sheipa_recv(spi, op->cmd.opcode,
					   sheipa_dummy_cycles(op),
					   op->data.buf.in, op->data.nbytes);
		return sheipa_mem_write_reg(spi, op);
	}

	if (!op->data.nbytes)
		return sheipa_mem_erase(spi, op);
	if (op->data.dir == SPI_MEM_DATA_IN)
		return sheipa_mem_read(spi, op);

	return sheipa_mem_write(spi, op);
}

static const struct spi_controller_mem_ops sheipa_spi_mem_ops = {
	.supports_op	= sheipa_spi_supports_op,
	.exec_op	= sheipa_spi_exec_op,
};

static int sheipa_spi_probe(struct platform_device *pdev)
{
	struct spi_controller *host;
	struct sheipa_spi *spi;
	int ret;

	host = devm_spi_alloc_host(&pdev->dev, sizeof(*spi));
	if (!host)
		return -ENOMEM;

	spi = spi_controller_get_devdata(host);

	spi->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(spi->base))
		return dev_err_probe(&pdev->dev, PTR_ERR(spi->base),
				     "failed to map registers\n");

	spi->clk = devm_clk_get_enabled(&pdev->dev, NULL);
	if (IS_ERR(spi->clk)) {
		/*
		 * Some boards describe the rate as a plain property instead
		 * of a clock provider.
		 */
		ret = device_property_read_u32(&pdev->dev, "clock-frequency",
					       &spi->max_freq);
		if (ret)
			return dev_err_probe(&pdev->dev, PTR_ERR(spi->clk),
					     "failed to get clock\n");
	} else {
		spi->max_freq = clk_get_rate(spi->clk);
	}

	if (!spi->max_freq)
		return dev_err_probe(&pdev->dev, -EINVAL, "clock rate is zero\n");

	host->dev.of_node = pdev->dev.of_node;
	host->mode_bits = SPI_CPHA | SPI_CPOL;
	host->bits_per_word_mask = SPI_BPW_MASK(8);
	host->num_chipselect = 1;
	host->mem_ops = &sheipa_spi_mem_ops;
	host->min_speed_hz = DIV_ROUND_UP(spi->max_freq, 0xffff);
	host->max_speed_hz = spi->max_freq;

	sheipa_disable(spi);

	/* Standard SPI, eight bit frames, one slave on chip select 0. */
	ret = sheipa_read(spi, SHEIPA_REG_CTRLR0);
	ret &= ~(SHEIPA_CTRLR0_DFS | SHEIPA_CTRLR0_FRF);
	ret |= FIELD_PREP(SHEIPA_CTRLR0_DFS, SHEIPA_CTRLR0_DFS_8BIT) |
	       FIELD_PREP(SHEIPA_CTRLR0_FRF, SHEIPA_CTRLR0_FRF_STANDARD);
	sheipa_write(spi, SHEIPA_REG_CTRLR0, ret);
	sheipa_write(spi, SHEIPA_REG_SER, 1);

	sheipa_set_speed(spi, spi->max_freq);
	sheipa_enable(spi);

	platform_set_drvdata(pdev, spi);

	ret = devm_spi_register_controller(&pdev->dev, host);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register controller\n");

	return 0;
}

static const struct of_device_id sheipa_spi_of_match[] = {
	{ .compatible = "realtek,sheipa-spi" },
	{}
};
MODULE_DEVICE_TABLE(of, sheipa_spi_of_match);

static struct platform_driver sheipa_spi_driver = {
	.probe	= sheipa_spi_probe,
	.driver	= {
		.name		= "spi-sheipa",
		.of_match_table	= sheipa_spi_of_match,
	},
};
module_platform_driver(sheipa_spi_driver);

MODULE_DESCRIPTION("Realtek Sheipa SPI controller driver");
MODULE_LICENSE("GPL");
