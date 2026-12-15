// SPDX-License-Identifier: GPL-2.0-only
/*
 * TIER: FAMILY
 * The Cortina-Access peripheral I2C master (BIW block) as a standard i2c_adapter, polled: the peripheral interrupt
 * controller its interrupt goes through has no driver. One block on every ca77xx SoC (RTL8277C, RTL9607F): the
 * address, clock and pad mux come from the DT. Register facts read from the stock G01 and X400AXF firmwares.
 */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define BIW_CFG			0x00
#define  BIW_CFG_CORE_EN	BIT(0)
#define  BIW_CFG_SOFT_RESET	BIT(1)
#define  BIW_CFG_PRER_SHIFT	16	/* pclk / (5 * SCL) - 1 */
#define BIW_CTRL		0x04
#define  BIW_CTRL_DONE		BIT(0)	/* written back to clear */
#define  BIW_CTRL_NAK		BIT(3)	/* the master NAKs the byte it reads */
#define  BIW_CTRL_WRITE		BIT(4)
#define  BIW_CTRL_READ		BIT(5)
#define  BIW_CTRL_STOP		BIT(6)
#define  BIW_CTRL_START		BIT(7)
#define BIW_TXR			0x08
#define BIW_RXR			0x0c
#define BIW_ACK			0x10
#define  BIW_ACK_LOST		BIT(0)	/* arbitration lost */
#define  BIW_ACK_BUSY		BIT(1)
#define  BIW_ACK_NAK		BIT(2)	/* the slave NAKed */
#define BIW_IE0			0x14	/* interrupt enables */
#define BIW_IE1			0x1c

#define BIW_BYTE_TIMEOUT_US	10000	/* a byte at 100 kHz takes ~90 us */
#define BIW_BUSY_TIMEOUT_US	100000

struct biw {
	struct i2c_adapter adap;
	void __iomem *base;
	u32 prer;
};

/* one command strobe, then the done flag; the ACK register says how the byte went */
static int biw_cmd(struct biw *biw, u32 ctrl)
{
	u32 v;
	int ret;

	writel(ctrl, biw->base + BIW_CTRL);
	ret = readl_poll_timeout(biw->base + BIW_CTRL, v, v & BIW_CTRL_DONE, 10, BIW_BYTE_TIMEOUT_US);
	if (ret)
		return ret;
	writel(v, biw->base + BIW_CTRL);
	v = readl(biw->base + BIW_ACK);
	if (v & BIW_ACK_LOST)
		return -EAGAIN;
	if (!(ctrl & BIW_CTRL_READ) && (v & BIW_ACK_NAK))
		return -ENXIO;
	return 0;
}

static void biw_hw_init(struct biw *biw)
{
	u32 cfg = readl(biw->base + BIW_CFG);

	if (cfg & BIW_CFG_CORE_EN) {
		writel(cfg | BIW_CFG_SOFT_RESET, biw->base + BIW_CFG);
		msleep(50);
		cfg &= ~BIW_CFG_SOFT_RESET;
		writel(cfg, biw->base + BIW_CFG);
	}
	writel(biw->prer << BIW_CFG_PRER_SHIFT | BIW_CFG_CORE_EN, biw->base + BIW_CFG);
	msleep(50);
	writel(0, biw->base + BIW_IE0);	/* polled */
	writel(0, biw->base + BIW_IE1);
}

/* a message not followed by another ends with STOP (and a read with NAK on its last byte) */
static int biw_msg(struct biw *biw, struct i2c_msg *msg, bool last)
{
	bool rd = msg->flags & I2C_M_RD;
	int i, ret;

	writel(i2c_8bit_addr_from_msg(msg), biw->base + BIW_TXR);
	ret = biw_cmd(biw, BIW_CTRL_START | BIW_CTRL_WRITE);
	if (ret)
		return ret;
	for (i = 0; i < msg->len; i++) {
		u32 end = (last && i == msg->len - 1) ? BIW_CTRL_STOP : 0;

		if (rd) {
			ret = biw_cmd(biw, BIW_CTRL_READ | (end ? BIW_CTRL_NAK | end : 0));
			if (ret)
				return ret;
			msg->buf[i] = readl(biw->base + BIW_RXR) & 0xff;
		} else {
			writel(msg->buf[i], biw->base + BIW_TXR);
			ret = biw_cmd(biw, BIW_CTRL_WRITE | end);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int biw_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct biw *biw = i2c_get_adapdata(adap);
	u32 v;
	int i, ret;

	ret = readl_poll_timeout(biw->base + BIW_ACK, v, !(v & BIW_ACK_BUSY), 10, BIW_BUSY_TIMEOUT_US);
	if (ret) {
		dev_warn(&adap->dev, "bus busy (ack 0x%x): controller re-initialised\n", v);
		biw_hw_init(biw);
		return ret;
	}
	for (i = 0; i < num; i++) {
		if (!msgs[i].len)
			return -EINVAL;
		ret = biw_msg(biw, &msgs[i], i == num - 1);
		if (ret) {
			if (biw_cmd(biw, BIW_CTRL_STOP))
				biw_hw_init(biw);
			return ret;
		}
	}
	return num;
}

static u32 biw_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm biw_algo = {
	.xfer = biw_xfer,
	.functionality = biw_func,
};

static const struct i2c_adapter_quirks biw_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN,
};

static int biw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 bus_hz = I2C_MAX_STANDARD_MODE_FREQ, pinmux[2];
	struct regmap *glb;
	struct clk *clk;
	struct biw *biw;
	int ret;

	biw = devm_kzalloc(dev, sizeof(*biw), GFP_KERNEL);
	if (!biw)
		return -ENOMEM;
	biw->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(biw->base))
		return PTR_ERR(biw->base);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");
	of_property_read_u32(dev->of_node, "clock-frequency", &bus_hz);
	if (!bus_hz || clk_get_rate(clk) < 5 * bus_hz)
		return dev_err_probe(dev, -EINVAL, "bus %u Hz impossible from %lu Hz\n", bus_hz, clk_get_rate(clk));
	biw->prer = clk_get_rate(clk) / (5 * bus_hz) - 1;

	/* the pads routed to the controller: <GLB offset, bits> */
	if (!of_property_read_u32_array(dev->of_node, "cortina,glb-pinmux", pinmux, 2)) {
		glb = syscon_regmap_lookup_by_phandle(dev->of_node, "cortina,glb");
		if (IS_ERR(glb))
			return dev_err_probe(dev, PTR_ERR(glb), "no GLB syscon\n");
		ret = regmap_update_bits(glb, pinmux[0], pinmux[1], pinmux[1]);
		if (ret)
			return dev_err_probe(dev, ret, "pinmux write\n");
	}
	biw_hw_init(biw);

	biw->adap.owner = THIS_MODULE;
	biw->adap.algo = &biw_algo;
	biw->adap.quirks = &biw_quirks;
	biw->adap.dev.parent = dev;
	biw->adap.dev.of_node = dev->of_node;
	strscpy(biw->adap.name, dev_name(dev), sizeof(biw->adap.name));
	i2c_set_adapdata(&biw->adap, biw);
	return devm_i2c_add_adapter(dev, &biw->adap);
}

static const struct of_device_id biw_of_match[] = {
	{ .compatible = "cortina,ca77xx-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, biw_of_match);

static struct platform_driver biw_driver = {
	.probe = biw_probe,
	.driver = { .name = "i2c-cortina-biw", .of_match_table = biw_of_match },
};
module_platform_driver(biw_driver);

MODULE_DESCRIPTION("Cortina-Access BIW I2C master (polled)");
MODULE_LICENSE("GPL");
