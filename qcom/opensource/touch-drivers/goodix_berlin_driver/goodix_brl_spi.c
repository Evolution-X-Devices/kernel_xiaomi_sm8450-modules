 /*
  * Goodix Touchscreen Driver
  * Copyright (C) 2020 - 2021 Goodix, Inc.
  *
  * This program is free software; you can redistribute it and/or modify
  * it under the terms of the GNU General Public License as published by
  * the Free Software Foundation; either version 2 of the License, or
  * (at your option) any later version.
  *
  * This program is distributed in the hope that it will be a reference
  * to you, when you are integrating the GOODiX's CTP IC into your system,
  * but WITHOUT ANY WARRANTY; without even the implied warranty of
  * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  * General Public License for more details.
  *
  */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/spi/spi.h>
#include <linux/version.h>

#include "goodix_ts_core.h"
#define TS_DRIVER_NAME		"gtx8_spi"

#define SPI_TRANS_PREFIX_LEN    1
#define REGISTER_WIDTH          4
#define SPI_READ_DUMMY_LEN      4
#define SPI_READ_PREFIX_LEN  \
		(SPI_TRANS_PREFIX_LEN + REGISTER_WIDTH + SPI_READ_DUMMY_LEN)
#define SPI_WRITE_PREFIX_LEN (SPI_TRANS_PREFIX_LEN + REGISTER_WIDTH)

#define SPI_WRITE_FLAG  0xF0
#define SPI_READ_FLAG   0xF1

#define GOODIX_SPI_BUF_SIZE	256

struct goodix_spi_data {
	struct mutex spi_lock;
	u8 *tx_buf;
	u8 *rx_buf;
};

static struct platform_device *goodix_pdev;
struct goodix_bus_interface goodix_spi_bus[MAX_SUPPORTED_TOUCH_PANELS];

/**
 * goodix_spi_read_bra- read device register through spi bus
 * @dev: pointer to device data
 * @addr: register address
 * @data: read buffer
 * @len: bytes to read
 * return: 0 - read ok, < 0 - spi transter error
 */
static int goodix_spi_read_bra(struct device *dev, unsigned int addr,
	unsigned char *data, unsigned int len)
{
	struct spi_device *spi = to_spi_device(dev);
	struct goodix_spi_data *spi_data = spi_get_drvdata(spi);
	u8 *rx_buf = NULL;
	u8 *tx_buf = NULL;
	bool use_prealloc = spi_data && len <= GOODIX_SPI_BUF_SIZE - SPI_READ_PREFIX_LEN;
	struct spi_transfer xfers;
	struct spi_message spi_msg;
	int ret = 0;

	if (use_prealloc) {
		mutex_lock(&spi_data->spi_lock);
		rx_buf = spi_data->rx_buf;
		tx_buf = spi_data->tx_buf;
		memset(tx_buf + SPI_READ_PREFIX_LEN, 0, len);
	} else {
		rx_buf = kzalloc(SPI_READ_PREFIX_LEN + len, GFP_KERNEL);
		tx_buf = kzalloc(SPI_READ_PREFIX_LEN + len, GFP_KERNEL);
		if (!rx_buf || !tx_buf) {
			ts_err("alloc tx/rx_buf failed, size:%u",
				SPI_READ_PREFIX_LEN + len);
			kfree(rx_buf);
			kfree(tx_buf);
			return -ENOMEM;
		}
	}

	spi_message_init(&spi_msg);
	memset(&xfers, 0, sizeof(xfers));

	/*spi_read tx_buf format: 0xF1 + addr(4bytes) + data*/
	tx_buf[0] = SPI_READ_FLAG;
	tx_buf[1] = (addr >> 24) & 0xFF;
	tx_buf[2] = (addr >> 16) & 0xFF;
	tx_buf[3] = (addr >> 8) & 0xFF;
	tx_buf[4] = addr & 0xFF;
	tx_buf[5] = 0xFF;
	tx_buf[6] = 0xFF;
	tx_buf[7] = 0xFF;
	tx_buf[8] = 0xFF;

	xfers.tx_buf = tx_buf;
	xfers.rx_buf = rx_buf;
	xfers.len = SPI_READ_PREFIX_LEN + len;
	xfers.cs_change = 0;
	spi_message_add_tail(&xfers, &spi_msg);
	ret = spi_sync(spi, &spi_msg);
	if (ret < 0) {
		ts_err("spi transfer error:%d", ret);
		goto exit;
	}
	memcpy(data, &rx_buf[SPI_READ_PREFIX_LEN], len);

exit:
	if (use_prealloc) {
		mutex_unlock(&spi_data->spi_lock);
	} else {
		kfree(rx_buf);
		kfree(tx_buf);
	}
	return ret;
}

static int goodix_spi_read(struct device *dev, unsigned int addr,
	unsigned char *data, unsigned int len)
{
	struct spi_device *spi = to_spi_device(dev);
	struct goodix_spi_data *spi_data = spi_get_drvdata(spi);
	const unsigned int prefix = SPI_READ_PREFIX_LEN - 1;
	u8 *rx_buf = NULL;
	u8 *tx_buf = NULL;
	bool use_prealloc = spi_data && len <= GOODIX_SPI_BUF_SIZE - prefix;
	struct spi_transfer xfers;
	struct spi_message spi_msg;
	int ret = 0;

	if (use_prealloc) {
		mutex_lock(&spi_data->spi_lock);
		rx_buf = spi_data->rx_buf;
		tx_buf = spi_data->tx_buf;
		memset(tx_buf + prefix, 0, len);
	} else {
		rx_buf = kzalloc(prefix + len, GFP_KERNEL);
		tx_buf = kzalloc(prefix + len, GFP_KERNEL);
		if (!rx_buf || !tx_buf) {
			ts_err("alloc tx/rx_buf failed, size:%u",
				prefix + len);
			kfree(rx_buf);
			kfree(tx_buf);
			return -ENOMEM;
		}
	}

	spi_message_init(&spi_msg);
	memset(&xfers, 0, sizeof(xfers));

	/*spi_read tx_buf format: 0xF1 + addr(4bytes) + data*/
	tx_buf[0] = SPI_READ_FLAG;
	tx_buf[1] = (addr >> 24) & 0xFF;
	tx_buf[2] = (addr >> 16) & 0xFF;
	tx_buf[3] = (addr >> 8) & 0xFF;
	tx_buf[4] = addr & 0xFF;
	tx_buf[5] = 0xFF;
	tx_buf[6] = 0xFF;
	tx_buf[7] = 0xFF;

	xfers.tx_buf = tx_buf;
	xfers.rx_buf = rx_buf;
	xfers.len = prefix + len;
	xfers.cs_change = 0;
	spi_message_add_tail(&xfers, &spi_msg);
	ret = spi_sync(spi, &spi_msg);
	if (ret < 0) {
		ts_err("spi transfer error:%d", ret);
		goto exit;
	}
	memcpy(data, &rx_buf[prefix], len);

exit:
	if (use_prealloc) {
		mutex_unlock(&spi_data->spi_lock);
	} else {
		kfree(rx_buf);
		kfree(tx_buf);
	}
	return ret;
}

/**
 * goodix_spi_write- write device register through spi bus
 * @dev: pointer to device data
 * @addr: register address
 * @data: write buffer
 * @len: bytes to write
 * return: 0 - write ok; < 0 - spi transter error.
 */
static int goodix_spi_write(struct device *dev, unsigned int addr,
		unsigned char *data, unsigned int len)
{
	struct spi_device *spi = to_spi_device(dev);
	struct goodix_spi_data *spi_data = spi_get_drvdata(spi);
	u8 *tx_buf = NULL;
	bool use_prealloc = spi_data && len <= GOODIX_SPI_BUF_SIZE - SPI_WRITE_PREFIX_LEN;
	struct spi_transfer xfers;
	struct spi_message spi_msg;
	int ret = 0;

	if (use_prealloc) {
		mutex_lock(&spi_data->spi_lock);
		tx_buf = spi_data->tx_buf;
	} else {
		tx_buf = kzalloc(SPI_WRITE_PREFIX_LEN + len, GFP_KERNEL);
		if (!tx_buf)
			return -ENOMEM;
	}

	spi_message_init(&spi_msg);
	memset(&xfers, 0, sizeof(xfers));

	tx_buf[0] = SPI_WRITE_FLAG;
	tx_buf[1] = (addr >> 24) & 0xFF;
	tx_buf[2] = (addr >> 16) & 0xFF;
	tx_buf[3] = (addr >> 8) & 0xFF;
	tx_buf[4] = addr & 0xFF;
	memcpy(&tx_buf[SPI_WRITE_PREFIX_LEN], data, len);
	xfers.tx_buf = tx_buf;
	xfers.len = SPI_WRITE_PREFIX_LEN + len;
	xfers.cs_change = 0;
	spi_message_add_tail(&xfers, &spi_msg);
	ret = spi_sync(spi, &spi_msg);
	if (ret < 0)
		ts_err("spi transfer error:%d", ret);

	if (use_prealloc)
		mutex_unlock(&spi_data->spi_lock);
	else
		kfree(tx_buf);
	return ret;
}

static void goodix_pdev_release(struct device *dev)
{
	ts_info("goodix pdev released");
	kfree(goodix_pdev);
}

#ifdef CONFIG_OF
static const struct of_device_id spi_matchs[] = {
	{.compatible = "goodix,gt9897S",},
	{.compatible = "goodix,gt9897T",},
	{.compatible = "goodix,gt9966S",},
	{.compatible = "goodix,gt9916S",},
	{.compatible = "goodix,gt9916S2",},
	{},
};
#endif

static int goodix_spi_probe(struct spi_device *spi)
{
	struct goodix_spi_data *spi_data;
	int ret = 0, idx;

	ts_info("goodix spi probe in");

	ret = goodix_check_ts_id_gpio(&spi->dev);
	if (ret)
		return ret;

	/* init spi_device */
	spi->mode          = SPI_MODE_0;
	spi->bits_per_word = 8;

	ret = spi_setup(spi);
	if (ret) {
		ts_err("failed set spi mode, %d", ret);
		return ret;
	}

	/* get ic type */
	ret = goodix_get_ic_type(spi->dev.of_node, spi_matchs);
	if (ret < 0)
		return ret;

	idx = goodix_get_touch_type(spi->dev.of_node);
	if (idx < 0 || idx >= MAX_SUPPORTED_TOUCH_PANELS) {
		ts_err("unsupported touch type idx:%d", idx);
		return -ENODEV;
	}

	spi_data = devm_kzalloc(&spi->dev, sizeof(*spi_data), GFP_KERNEL);
	if (!spi_data)
		return -ENOMEM;
	/* Separate devm_kmalloc allocations guarantee ARCH_DMA_MINALIGN isolation */
	spi_data->tx_buf = devm_kmalloc(&spi->dev, GOODIX_SPI_BUF_SIZE, GFP_KERNEL);
	spi_data->rx_buf = devm_kmalloc(&spi->dev, GOODIX_SPI_BUF_SIZE, GFP_KERNEL);
	if (!spi_data->tx_buf || !spi_data->rx_buf)
		return -ENOMEM;
	mutex_init(&spi_data->spi_lock);
	spi_set_drvdata(spi, spi_data);

	goodix_spi_bus[idx].ic_type = ret;
	goodix_spi_bus[idx].bus_type = GOODIX_BUS_TYPE_SPI;
	goodix_spi_bus[idx].dev = &spi->dev;
	if (goodix_spi_bus[idx].ic_type == IC_TYPE_BERLIN_A)
		goodix_spi_bus[idx].read = goodix_spi_read_bra;
	else
		goodix_spi_bus[idx].read = goodix_spi_read;
	goodix_spi_bus[idx].write = goodix_spi_write;
	/* ts core device */
	goodix_pdev = kzalloc(sizeof(struct platform_device), GFP_KERNEL);
	if (!goodix_pdev)
		return -ENOMEM;

	if (idx)
		goodix_pdev->name = GOODIX_CORE_DEVICE_2_NAME;
	else
		goodix_pdev->name = GOODIX_CORE_DEVICE_NAME;

	goodix_pdev->id = 0;
	goodix_pdev->num_resources = 0;
	/*
	 * you can find this platform dev in
	 * /sys/devices/platfrom/goodix_ts.0
	 * goodix_pdev->dev.parent = &client->dev;
	 */
	goodix_pdev->dev.platform_data = &goodix_spi_bus[idx];
	goodix_pdev->dev.release = goodix_pdev_release;

	/*
	 * register platform device, then the goodix_ts_core
	 * module will probe the touch deivce.
	 */
	ret = platform_device_register(goodix_pdev);
	if (ret) {
		ts_err("failed register goodix platform device, %d", ret);
		goto err_pdev;
	}
	ts_info("spi probe out");
	return 0;

err_pdev:
	kfree(goodix_pdev);
	goodix_pdev = NULL;
	ts_info("spi probe out, %d", ret);
	return ret;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 19, 0))
	static void goodix_spi_remove(struct spi_device *spi)
	{
	platform_device_unregister(goodix_pdev);
	}
#else
	static int goodix_spi_remove(struct spi_device *spi)
	{
	platform_device_unregister(goodix_pdev);
	return 0;
	}
#endif

static const struct spi_device_id spi_id_table[] = {
	{TS_DRIVER_NAME, 0},
	{},
};

static struct spi_driver goodix_spi_driver = {
	.driver = {
		.name = TS_DRIVER_NAME,
		//.owner = THIS_MODULE,
		.of_match_table = spi_matchs,
	},
	.id_table = spi_id_table,
	.probe = goodix_spi_probe,
	.remove = goodix_spi_remove,
};

int goodix_spi_bus_init(void)
{
	ts_info("Goodix spi driver init");
	return spi_register_driver(&goodix_spi_driver);
}

void goodix_spi_bus_exit(void)
{
	ts_info("Goodix spi driver exit");
	spi_unregister_driver(&goodix_spi_driver);
}
