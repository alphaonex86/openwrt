// SPDX-License-Identifier: GPL-2.0-only
/*
 * TIER: CHIP
 * RTL8277C USB2/USB3 PHYs in front of the DWC3 host at 0xf0200000.
 * Register facts read from the stock firmware (G01 1.2.16C) and its VM trace.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

/* GLB block offsets */
#define GLB_RESET0		0x98
#define  GLB_RESET0_USBCORE	BIT(13)
#define GLB_RESET1		0x9c
#define  GLB_RESET1_USB2PORT1	BIT(5)
#define GLB_PHY_CTRL		0xc4
#define GLB_PHY_PWR		0x36c

/* the USB3 S2 lane's entry of the SoC's SerDes power table */
#define S2USB3_CTRL_SET		0x00180000
#define S2USB3_CTRL_CLR		0x00600000
#define S2USB3_PWR_ON_SET	0x30040800
#define S2USB3_PWR_ON_CLR	0x00001010
#define S2USB3_PWR_OFF_SET	0x00000010

#define U2_PORT_CFG_IDLE	0x00080064
#define U2_PORT_CFG_STROBE	0x00000064
#define U2_PORT0_EXT		0x10
#define U2_PORT1_EXT		0x14

#define U3_HOST_ENABLE		0x80000300
#define U3_EXT_HOLD		BIT(28)

struct rtl8277c_usb2 {
	void __iomem *base;
	u8 *params[2];
	int nparams[2];
};

struct rtl8277c_usb3 {
	void __iomem *host;
	void __iomem *ext;
	void __iomem *port;
	struct regmap *glb;
	struct gpio_desc *vbus;
	u16 *params;
	int nparams;
};

/* the value in bits 31:24, then the register address strobed in a nibble at a time, low nibble first */
static void u2_port_write(void __iomem *reg, u8 addr, u8 data)
{
	int shift;

	for (shift = 0; shift <= 4; shift += 4) {
		u32 v = (u32)data << 24 | (u32)((addr >> shift) & 0xf) << 20;

		writel(v | U2_PORT_CFG_IDLE, reg);
		writel(v | U2_PORT_CFG_STROBE, reg);
		writel(v | U2_PORT_CFG_IDLE, reg);
	}
}

static int rtl8277c_usb2_init(struct phy *phy)
{
	struct rtl8277c_usb2 *u2 = phy_get_drvdata(phy);
	int port, i;

	for (port = 0; port < 2; port++)
		for (i = 0; i < u2->nparams[port]; i += 2)
			u2_port_write(u2->base + port * 8, u2->params[port][i], u2->params[port][i + 1]);

	writel((readl(u2->base + U2_PORT0_EXT) & ~BIT(9)) | BIT(7), u2->base + U2_PORT0_EXT);
	writel(readl(u2->base + U2_PORT1_EXT) & ~BIT(25), u2->base + U2_PORT1_EXT);
	return 0;
}

static int rtl8277c_usb3_init(struct phy *phy)
{
	struct rtl8277c_usb3 *u3 = phy_get_drvdata(phy);
	int i, ret;

	for (i = 0; i < u3->nparams; i += 2)
		writel(u3->params[i + 1], u3->port + (u3->params[i] << 2));
	writel(readl(u3->ext) & ~U3_EXT_HOLD, u3->ext);

	if (!u3->vbus)
		return 0;
	ret = gpiod_direction_output(u3->vbus, 1);
	if (ret)
		return ret;
	msleep(100);
	return 0;
}

static int rtl8277c_usb3_exit(struct phy *phy)
{
	struct rtl8277c_usb3 *u3 = phy_get_drvdata(phy);

	if (u3->vbus)
		gpiod_set_value_cansleep(u3->vbus, 0);
	return 0;
}

static const struct phy_ops rtl8277c_usb2_ops = {
	.init = rtl8277c_usb2_init,
	.owner = THIS_MODULE,
};

static const struct phy_ops rtl8277c_usb3_ops = {
	.init = rtl8277c_usb3_init,
	.exit = rtl8277c_usb3_exit,
	.owner = THIS_MODULE,
};

/* reads "prop" (pairs of elements of the given size) into a devm array */
static int read_params(struct device *dev, const char *prop, size_t elem, void **out)
{
	int n = of_property_count_elems_of_size(dev->of_node, prop, elem);
	int ret;

	if (n <= 0 || n % 2)
		return dev_err_probe(dev, -EINVAL, "%s: %d elements, need address/value pairs\n", prop, n);
	*out = devm_kcalloc(dev, n, elem, GFP_KERNEL);
	if (!*out)
		return -ENOMEM;
	ret = elem == 1 ? of_property_read_u8_array(dev->of_node, prop, *out, n)
			: of_property_read_u16_array(dev->of_node, prop, *out, n);
	if (ret)
		return dev_err_probe(dev, ret, "%s unreadable\n", prop);
	return n;
}

static int glb_write_bits(struct device *dev, struct regmap *glb, unsigned int reg, u32 mask, u32 val)
{
	int ret = regmap_write_bits(glb, reg, mask, val);

	if (ret)
		dev_err(dev, "GLB 0x%x write failed: %d\n", reg, ret);
	return ret;
}

static int rtl8277c_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const char * const props[2] = { "realtek,port0-params", "realtek,port1-params" };
	struct rtl8277c_usb2 *u2;
	struct phy_provider *provider;
	struct regmap *glb;
	unsigned int status;
	struct phy *phy;
	int port, ret;

	u2 = devm_kzalloc(dev, sizeof(*u2), GFP_KERNEL);
	if (!u2)
		return -ENOMEM;
	u2->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(u2->base))
		return PTR_ERR(u2->base);
	glb = syscon_regmap_lookup_by_phandle(dev->of_node, "realtek,glb");
	if (IS_ERR(glb))
		return dev_err_probe(dev, PTR_ERR(glb), "no GLB syscon\n");
	for (port = 0; port < 2; port++) {
		ret = read_params(dev, props[port], 1, (void **)&u2->params[port]);
		if (ret < 0)
			return ret;
		u2->nparams[port] = ret;
	}

	/* the USB core reset pulse (active high), then port 1 out of reset if held */
	ret = glb_write_bits(dev, glb, GLB_RESET0, GLB_RESET0_USBCORE, GLB_RESET0_USBCORE);
	if (ret)
		return ret;
	msleep(20);
	ret = glb_write_bits(dev, glb, GLB_RESET0, GLB_RESET0_USBCORE, 0);
	if (ret)
		return ret;
	msleep(20);
	ret = regmap_read(glb, GLB_RESET1, &status);
	if (ret)
		return dev_err_probe(dev, ret, "GLB reset status unreadable\n");
	if (status & GLB_RESET1_USB2PORT1) {
		ret = glb_write_bits(dev, glb, GLB_RESET1, GLB_RESET1_USB2PORT1, 0);
		if (ret)
			return ret;
	}
	for (port = 0; port < 2; port++)
		writel(readl(u2->base + port * 8) | U2_PORT_CFG_IDLE, u2->base + port * 8);

	phy = devm_phy_create(dev, NULL, &rtl8277c_usb2_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "phy create failed\n");
	phy_set_drvdata(phy, u2);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static void rtl8277c_usb3_power_off(void *data)
{
	struct rtl8277c_usb3 *u3 = data;

	regmap_write_bits(u3->glb, GLB_PHY_PWR, S2USB3_PWR_ON_SET | S2USB3_PWR_OFF_SET, S2USB3_PWR_OFF_SET);
}

static int rtl8277c_usb3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtl8277c_usb3 *u3;
	struct phy_provider *provider;
	struct phy *phy;
	int ret;

	u3 = devm_kzalloc(dev, sizeof(*u3), GFP_KERNEL);
	if (!u3)
		return -ENOMEM;
	u3->host = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(u3->host))
		return PTR_ERR(u3->host);
	u3->ext = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(u3->ext))
		return PTR_ERR(u3->ext);
	u3->port = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(u3->port))
		return PTR_ERR(u3->port);
	u3->glb = syscon_regmap_lookup_by_phandle(dev->of_node, "realtek,glb");
	if (IS_ERR(u3->glb))
		return dev_err_probe(dev, PTR_ERR(u3->glb), "no GLB syscon\n");
	u3->vbus = devm_gpiod_get_optional(dev, "vbus", GPIOD_ASIS);
	if (IS_ERR(u3->vbus))
		return dev_err_probe(dev, PTR_ERR(u3->vbus), "vbus gpio\n");
	ret = read_params(dev, "realtek,params", 2, (void **)&u3->params);
	if (ret < 0)
		return ret;
	u3->nparams = ret;

	/* the S2 SerDes lane powered for USB3 */
	ret = glb_write_bits(dev, u3->glb, GLB_PHY_CTRL, S2USB3_CTRL_SET | S2USB3_CTRL_CLR, S2USB3_CTRL_SET);
	if (ret)
		return ret;
	ret = glb_write_bits(dev, u3->glb, GLB_PHY_PWR, S2USB3_PWR_ON_SET | S2USB3_PWR_ON_CLR, S2USB3_PWR_ON_SET);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, rtl8277c_usb3_power_off, u3);
	if (ret)
		return ret;
	msleep(20);
	writel(readl(u3->host) | U3_HOST_ENABLE, u3->host);

	phy = devm_phy_create(dev, NULL, &rtl8277c_usb3_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "phy create failed\n");
	phy_set_drvdata(phy, u3);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);
	/* the DWC3 is this node's child: its first register read stalls the bus until the lines above ran */
	return devm_of_platform_populate(dev);
}

static const struct of_device_id rtl8277c_usb2_of_match[] = {
	{ .compatible = "realtek,rtl8277c-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, rtl8277c_usb2_of_match);

static const struct of_device_id rtl8277c_usb3_of_match[] = {
	{ .compatible = "realtek,rtl8277c-usb3-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, rtl8277c_usb3_of_match);

static struct platform_driver rtl8277c_usb2_driver = {
	.probe = rtl8277c_usb2_probe,
	.driver = { .name = "rtl8277c-usb2-phy", .of_match_table = rtl8277c_usb2_of_match },
};

static struct platform_driver rtl8277c_usb3_driver = {
	.probe = rtl8277c_usb3_probe,
	.driver = { .name = "rtl8277c-usb3-phy", .of_match_table = rtl8277c_usb3_of_match },
};

/* in order: the USB2 probe releases the core reset the DWC3 (created by the USB3 probe) needs */
static struct platform_driver * const rtl8277c_usb_drivers[] = {
	&rtl8277c_usb2_driver,
	&rtl8277c_usb3_driver,
};

static int __init rtl8277c_usb_phy_init(void)
{
	return platform_register_drivers(rtl8277c_usb_drivers, ARRAY_SIZE(rtl8277c_usb_drivers));
}
module_init(rtl8277c_usb_phy_init);

static void __exit rtl8277c_usb_phy_exit(void)
{
	platform_unregister_drivers(rtl8277c_usb_drivers, ARRAY_SIZE(rtl8277c_usb_drivers));
}
module_exit(rtl8277c_usb_phy_exit);

MODULE_DESCRIPTION("RTL8277C USB2/USB3 PHY");
MODULE_LICENSE("GPL");
