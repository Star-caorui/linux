// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * The Wi-Fi of MediaTek MT6833's connsys (CONNAC 1.x, A-die MT6631).
 *
 * The WMAC is an MT7663 core (1x1) behind a 1 MiB window on the SoC's bus, with the same
 * register map, PDMA rings and MCU protocol. What differs:
 * - It lives in connsys, which Bluetooth, GPS and FM share: the connsys driver powers it on,
 *   copies the ROM patches (Wi-Fi's included) into connsys' reserved memory and runs the WMT
 *   bring-up with the RF calibration. Wi-Fi itself sends nothing over WMT.
 * - No PCIe: no doorbell, no PCIe interrupt enable, no HIF2.
 * - Two of the RAM firmware's regions go straight into connsys' reserved memory (EMI).
 * - No efuse: the calibration is the board's NVRAM (nvdata's WIFI), which the bootloader passes as
 *   mediatek,nvram-data and the firmware takes whole in one command; the MAC address is in it.
 * - Receive descriptors carry a fifth word.
 */

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-connsys.h>
#include "mt7615.h"

static struct mtk_connsys *mt6833_connsys(struct device *dev)
{
	struct device_node *np;
	struct mtk_connsys *cs;

	np = of_parse_phandle(dev->of_node, "mediatek,connsys", 0);
	if (!np)
		return ERR_PTR(-EINVAL);
	cs = mtk_connsys_get(np);
	of_node_put(np);
	return cs;
}

/*
 * from mt7615_init_hardware(), after the EEPROM defaults: the board's NVRAM, which the bootloader
 * passes as mediatek,nvram-data, and its MAC address unless the tree gives one
 */
int mt6833_wmac_init(struct mt7615_dev *dev)
{
	struct device *pdev = dev->mt76.dev;
	const void *nvram;
	u8 mac[ETH_ALEN];
	int len;

	if (!is_mt6833(&dev->mt76))
		return 0;

	nvram = of_get_property(pdev->of_node, "mediatek,nvram-data", &len);
	if (!nvram || len != MT6833_NVRAM_SIZE) {
		dev_warn(pdev, "no mediatek,nvram-data of %d bytes: uncalibrated\n",
			 MT6833_NVRAM_SIZE);
		return 0;
	}
	dev->nvram = devm_kmemdup(pdev, nvram, MT6833_NVRAM_SIZE, GFP_KERNEL);
	if (!dev->nvram)
		return -ENOMEM;

	/* WIFI_CFG_PARAM_STRUCT: two version words, then the MAC address */
	if (of_get_mac_address(pdev->of_node, mac) && is_valid_ether_addr(dev->nvram + 4))
		ether_addr_copy(dev->mphy.macaddr, dev->nvram + 4);
	return 0;
}

/*
 * The host owns the WMAC (driver own) or the firmware does (firmware own, where it may sleep).
 * After connsys' power-on it is the firmware's, and while it is, the host's writes to the PDMA
 * do not stick: take it before mt76 sets up the rings (mt76 only does in mt7615_mcu_init(), on
 * PCIe chips that come up owned by the host), as MediaTek's wlanAdapterStart() does first.
 */
/* prototype, for the A/B test: leave driver own to mt7615_mcu_init() as on PCIe */
static bool mt6833_early_own = true;
module_param(mt6833_early_own, bool, 0644);
MODULE_PARM_DESC(mt6833_early_own, "MT6833 prototype: take driver own before the PDMA setup");

static int mt6833_drv_own(struct device *dev, void __iomem *base)
{
	u32 val = readl(base + MT6833_LPCTL);
	int ret;

	dev_info(dev, "LPCTL %08x at probe, early driver own %d\n", val, mt6833_early_own);
	if (!mt6833_early_own)
		return 0;
	writel(MT_CFG_LPCR_HOST_DRV_OWN, base + MT6833_LPCTL);
	ret = readl_poll_timeout(base + MT6833_LPCTL, val, !(val & MT_CFG_LPCR_HOST_FW_OWN),
				 100, 100 * USEC_PER_MSEC);
	if (ret)
		dev_err(dev, "no driver own (LPCTL %08x)\n", val);
	return ret;
}

/* back to the state of connsys' power-on: also when the firmware never started */
static void mt6833_fw_own(void __iomem *base)
{
	writel(MT_CFG_LPCR_HOST_FW_OWN, base + MT6833_LPCTL);
}

/*
 * DEBUG: the WMAC's 1 MiB window, raw (32-bit reads, no address translation), and
 * CONN_HIF_ON_ADDR_REMAP1 (0x700c), which retargets parts of it: to look for the Wi-Fi CPU's
 * memories. Reading where nothing answers may hang the bus.
 */
static struct dentry *mt6833_dbg_dir;
static void __iomem *mt6833_dbg_base;
static struct mt7615_dev *mt6833_dbg_dev;

static ssize_t mt6833_win_read(struct file *file, char __user *ubuf, size_t count, loff_t *ppos)
{
	u32 buf[64];
	size_t done = 0;

	if (*ppos < 0 || (*ppos & 3) || (count & 3))
		return -EINVAL;
	if (mt6833_dbg_dev && test_bit(MT76_STATE_PM, &mt6833_dbg_dev->mphy.state))
		return -EBUSY;
	while (done < count && *ppos < SZ_1M) {
		size_t n = min3(count - done, sizeof(buf), (size_t)(SZ_1M - *ppos));
		int i;

		for (i = 0; i < n / 4; i++)
			buf[i] = readl(mt6833_dbg_base + *ppos + i * 4);
		if (copy_to_user(ubuf + done, buf, n))
			return -EFAULT;
		done += n;
		*ppos += n;
	}
	return done;
}

static const struct file_operations mt6833_win_fops = {
	.owner = THIS_MODULE,
	.read = mt6833_win_read,
	.llseek = default_llseek,
};

static int mt6833_remap_get(void *data, u64 *val)
{
	*val = readl(mt6833_dbg_base + 0x700c);
	return 0;
}

static int mt6833_remap_set(void *data, u64 val)
{
	writel(val, mt6833_dbg_base + 0x700c);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(mt6833_remap_fops, mt6833_remap_get, mt6833_remap_set, "0x%08llx\n");

static void mt6833_debugfs(struct mt7615_dev *dev, void __iomem *base)
{
	mt6833_dbg_dev = dev;
	mt6833_dbg_base = base;
	mt6833_dbg_dir = debugfs_create_dir("mt6833-wmac", NULL);
	debugfs_create_file_size("window", 0400, mt6833_dbg_dir, NULL, &mt6833_win_fops, SZ_1M);
	debugfs_create_file_unsafe("remap1", 0600, mt6833_dbg_dir, NULL, &mt6833_remap_fops);
	debugfs_create_u32("deep_sleeps", 0400, mt6833_dbg_dir, &dev->mt6833_deep_sleeps);
	debugfs_create_u32("fw_owns", 0400, mt6833_dbg_dir, &dev->mt6833_fw_owns);
	debugfs_create_u32("skip_token", 0400, mt6833_dbg_dir, &dev->mt6833_skip_token);
	debugfs_create_u32("skip_wake", 0400, mt6833_dbg_dir, &dev->mt6833_skip_wake);
	debugfs_create_u32("skip_busy", 0400, mt6833_dbg_dir, &dev->mt6833_skip_busy);
	debugfs_create_atomic_t("pm_reg_skips", 0400, mt6833_dbg_dir, &dev->mt6833_pm_reg_skips);
}

static int mt6833_wmac_probe(struct platform_device *pdev)
{
	struct mtk_connsys *cs;
	void __iomem *mem_base;
	int irq, ret;

	cs = mt6833_connsys(&pdev->dev);
	if (IS_ERR(cs))
		return dev_err_probe(&pdev->dev, PTR_ERR(cs), "connsys\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	mem_base = devm_platform_get_and_ioremap_resource(pdev, 0, NULL);
	if (IS_ERR(mem_base))
		return PTR_ERR(mem_base);

	/* buffer addresses in the descriptors are 32 bits wide */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* nothing in the window answers before connsys is up */
	ret = mtk_connsys_power_on(cs);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "connsys power-on\n");

	ret = mt6833_drv_own(&pdev->dev, mem_base);
	if (ret)
		goto err_power_off;

	ret = mt7615_mmio_probe(&pdev->dev, mem_base, irq, mt7663e_reg_map, 0x6833 << 16);
	if (ret)
		goto err_fw_own;
	mt6833_debugfs(platform_get_drvdata(pdev), mem_base);
	return 0;

err_fw_own:
	mt6833_fw_own(mem_base);
err_power_off:
	mtk_connsys_power_off(cs);
	return ret;
}

static void mt6833_wmac_remove(struct platform_device *pdev)
{
	struct mt7615_dev *dev = platform_get_drvdata(pdev);
	struct mtk_connsys *cs = mt6833_connsys(&pdev->dev);
	void __iomem *base = dev->mt76.mmio.regs;

	debugfs_remove_recursive(mt6833_dbg_dir);
	mt6833_dbg_dev = NULL;
	mt7615_unregister_device(dev);
	mt6833_fw_own(base);
	if (!IS_ERR(cs))
		mtk_connsys_power_off(cs);
}

static const struct of_device_id mt6833_wmac_of_match[] = {
	{ .compatible = "mediatek,mt6833-wmac" },
	{},
};
MODULE_DEVICE_TABLE(of, mt6833_wmac_of_match);

struct platform_driver mt6833_wmac_driver = {
	.driver = {
		.name = "mt6833-wmac",
		.of_match_table = mt6833_wmac_of_match,
	},
	.probe = mt6833_wmac_probe,
	.remove = mt6833_wmac_remove,
};

MODULE_FIRMWARE(MT6833_FIRMWARE_N9);
