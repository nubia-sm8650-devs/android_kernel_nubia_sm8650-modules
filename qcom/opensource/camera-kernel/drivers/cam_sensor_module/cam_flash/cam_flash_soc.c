// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/led-class-flash.h>
#include "cam_flash_soc.h"
#include "cam_res_mgr_api.h"

void cam_flash_put_source_node_data(struct cam_flash_ctrl *fctrl)
{
	uint32_t count = 0, i = 0;
	struct cam_flash_private_soc *soc_private = NULL;

	if (!fctrl) {
		CAM_ERR(CAM_FLASH, "NULL flash control structure");
		return;
	}

	soc_private = fctrl->soc_info.soc_private;

	if (fctrl->switch_trigger) {
		CAM_DBG(CAM_FLASH, "switch trigger: %s",
			soc_private->switch_trigger_name);
		cam_res_mgr_led_trigger_unregister(fctrl->switch_trigger);
	}

	if (fctrl->flash_num_sources) {
		if (fctrl->flash_num_sources > CAM_FLASH_MAX_LED_TRIGGERS) {
			CAM_ERR(CAM_FLASH, "Invalid LED count: %d", count);
			return;
		}

		count = fctrl->flash_num_sources;

		for (i = 0; i < count; i++) {
			CAM_DBG(CAM_FLASH, "Flash default trigger %s",
				soc_private->flash_trigger_name[i]);
			cam_res_mgr_led_trigger_unregister(
				fctrl->flash_trigger[i]);
		}
	}

	if (fctrl->torch_num_sources) {
		if (fctrl->torch_num_sources > CAM_FLASH_MAX_LED_TRIGGERS) {
			CAM_ERR(CAM_FLASH, "Invalid LED count: %d", count);
			return;
		}

		count = fctrl->torch_num_sources;

		for (i = 0; i < count; i++) {
			CAM_DBG(CAM_FLASH, "Flash default trigger %s",
				soc_private->flash_trigger_name[i]);
			cam_res_mgr_led_trigger_unregister(
				fctrl->torch_trigger[i]);
		}
	}
}

#if __or(IS_REACHABLE(CONFIG_LEDS_QPNP_FLASH_V2), \
			IS_REACHABLE(CONFIG_LEDS_QTI_FLASH))
static int32_t cam_get_source_node_info(
	struct device_node *of_node,
	struct cam_flash_ctrl *fctrl,
	struct cam_flash_private_soc *soc_private)
{
	int32_t rc = 0;
	uint32_t count = 0, i = 0;
	struct device_node *flash_src_node = NULL;
	struct device_node *torch_src_node = NULL;
	struct device_node *switch_src_node = NULL;

	soc_private->is_wled_flash =
		of_property_read_bool(of_node, "wled-flash-support");

	switch_src_node = of_parse_phandle(of_node, "switch-source", 0);
	if (!switch_src_node) {
		CAM_WARN(CAM_FLASH, "switch_src_node NULL");
	} else {
		rc = of_property_read_string(switch_src_node,
			"qcom,default-led-trigger",
			&soc_private->switch_trigger_name);
		if (rc) {
			CAM_ERR(CAM_FLASH,
				"default-led-trigger read failed rc=%d", rc);
		} else {
			CAM_DBG(CAM_FLASH, "switch trigger %s",
				soc_private->switch_trigger_name);
			cam_res_mgr_led_trigger_register(
				soc_private->switch_trigger_name,
				&fctrl->switch_trigger);
		}

		of_node_put(switch_src_node);
	}

	if (of_get_property(of_node, "flash-source", &count)) {
		count /= sizeof(uint32_t);

		if (count > CAM_FLASH_MAX_LED_TRIGGERS) {
			CAM_ERR(CAM_FLASH, "Invalid LED count: %d", count);
			return -EINVAL;
		}

		fctrl->flash_num_sources = count;

		for (i = 0; i < count; i++) {
			flash_src_node = of_parse_phandle(of_node,
				"flash-source", i);
			if (!flash_src_node) {
				CAM_WARN(CAM_FLASH, "flash_src_node NULL");
				continue;
			}

			rc = of_property_read_string(flash_src_node,
				"qcom,default-led-trigger",
				&soc_private->flash_trigger_name[i]);
			if (rc) {
				CAM_WARN(CAM_FLASH,
				"defalut-led-trigger read failed rc=%d", rc);
				of_node_put(flash_src_node);
				continue;
			}

			CAM_DBG(CAM_FLASH, "Flash default trigger %s",
				soc_private->flash_trigger_name[i]);
			cam_res_mgr_led_trigger_register(
				soc_private->flash_trigger_name[i],
				&fctrl->flash_trigger[i]);

			if (soc_private->is_wled_flash) {
				rc = cam_flash_led_prepare(
					fctrl->flash_trigger[i],
					QUERY_MAX_AVAIL_CURRENT,
					&soc_private->flash_max_current[i],
					true);
				if (rc) {
					CAM_ERR(CAM_FLASH,
					"WLED FLASH max_current read fail: %d",
						rc);
					of_node_put(flash_src_node);
					rc = 0;
					continue;
				}
			} else {
				rc = of_property_read_u32(flash_src_node,
					"qcom,max-current",
					&soc_private->flash_max_current[i]);
				rc &= of_property_read_u32(flash_src_node,
					"qcom,max-current-ma",
					&soc_private->flash_max_current[i]);
				if (rc < 0) {
					CAM_WARN(CAM_FLASH,
					"LED FLASH max-current read fail: %d",
						rc);
					of_node_put(flash_src_node);
					continue;
				}
			}

			/* Read operational-current */
			if (of_property_read_u32(flash_src_node,
				"qcom,current-ma",
				&soc_private->flash_op_current[i])) {
				CAM_DBG(CAM_FLASH, "op-current: read failed");
			}

			/* Read max-duration */
			rc = of_property_read_u32(flash_src_node,
				"qcom,duration-ms",
				&soc_private->flash_max_duration[i]);
			if (rc) {
				CAM_DBG(CAM_FLASH,
					"max-duration prop unavailable: %d",
					rc);
				rc = 0;
			}
			of_node_put(flash_src_node);

			CAM_DBG(CAM_FLASH, "MainFlashMaxCurrent[%d]: %d",
				i, soc_private->flash_max_current[i]);
		}
	}

	if (of_get_property(of_node, "torch-source", &count)) {
		count /= sizeof(uint32_t);
		if (count > CAM_FLASH_MAX_LED_TRIGGERS) {
			CAM_ERR(CAM_FLASH, "Invalid LED count : %d", count);
			return -EINVAL;
		}

		fctrl->torch_num_sources = count;

		CAM_DBG(CAM_FLASH, "torch_num_sources = %d",
			fctrl->torch_num_sources);
		for (i = 0; i < count; i++) {
			torch_src_node = of_parse_phandle(of_node,
				"torch-source", i);
			if (!torch_src_node) {
				CAM_WARN(CAM_FLASH, "torch_src_node NULL");
				continue;
			}

			rc = of_property_read_string(torch_src_node,
				"qcom,default-led-trigger",
				&soc_private->torch_trigger_name[i]);
			if (rc < 0) {
				CAM_WARN(CAM_FLASH,
					"default-trigger read failed");
				of_node_put(torch_src_node);
				continue;
			}

			CAM_DBG(CAM_FLASH, "Torch default trigger %s",
				soc_private->torch_trigger_name[i]);
			cam_res_mgr_led_trigger_register(
				soc_private->torch_trigger_name[i],
				&fctrl->torch_trigger[i]);

			if (soc_private->is_wled_flash) {
				rc = cam_flash_led_prepare(
					fctrl->torch_trigger[i],
					QUERY_MAX_AVAIL_CURRENT,
					&soc_private->torch_max_current[i],
					true);
				if (rc) {
					CAM_ERR(CAM_FLASH,
					"WLED TORCH max_current read fail: %d",
					rc);
					of_node_put(torch_src_node);
					continue;
				}
			} else {
				rc = of_property_read_u32(torch_src_node,
					"qcom,max-current",
					&soc_private->torch_max_current[i]);
				rc &= of_property_read_u32(torch_src_node,
					"qcom,max-current-ma",
					&soc_private->torch_max_current[i]);
				if (rc < 0) {
					CAM_WARN(CAM_FLASH,
					"LED-TORCH max-current read failed: %d",
						rc);
					of_node_put(torch_src_node);
					continue;
				}
			}

			/* Read operational-current */
			rc = of_property_read_u32(torch_src_node,
				"qcom,current-ma",
				&soc_private->torch_op_current[i]);
			if (rc < 0) {
				CAM_WARN(CAM_FLASH,
					"op-current prop unavailable: %d", rc);
				rc = 0;
			}

			of_node_put(torch_src_node);

			CAM_DBG(CAM_FLASH, "TorchMaxCurrent[%d]: %d",
				i, soc_private->torch_max_current[i]);
		}
	}

	return rc;
}
#endif

int32_t cam_flash_led_class_get(struct cam_flash_ctrl *fctrl)
{
	struct device *dev = fctrl->soc_info.dev;
	struct cam_flash_private_soc *soc_private =
		fctrl->soc_info.soc_private;
	struct device_node *of_node = fctrl->of_node;
	struct device_node *led_node;
	struct led_classdev *led_cdev;
	const char *name;
	int count, i, slot;
	int32_t rc = 0;

	count = of_property_count_strings(of_node, "led-names");
	if (count < 0)
		return 0;

	for (i = 0; i < count; i++) {
		rc = of_property_read_string_index(of_node, "led-names", i,
			&name);
		if (rc)
			return rc;

		led_node = of_parse_phandle(of_node, "leds", i);
		if (!led_node) {
			CAM_ERR(CAM_FLASH, "leds index %d has no phandle", i);
			return -ENODEV;
		}

		slot = name[strlen(name) - 1] - '0';
		if (slot < 0 || slot >= CAM_FLASH_MAX_LED_TRIGGERS) {
			CAM_ERR(CAM_FLASH, "led name %s out of range", name);
			of_node_put(led_node);
			return -EINVAL;
		}

		led_cdev = devm_of_led_get(dev, i);
		if (IS_ERR(led_cdev)) {
			rc = PTR_ERR(led_cdev);
			CAM_ERR(CAM_FLASH, "led %s get failed rc %d", name,
				rc);
			of_node_put(led_node);
			return rc;
		}

		if (!strncmp(name, "flash", strlen("flash"))) {
			struct led_classdev_flash *fled =
				lcdev_to_flcdev(led_cdev);

			if (!(led_cdev->flags & LED_DEV_CAP_FLASH)) {
				CAM_ERR(CAM_FLASH,
					"led %s has no flash mode", name);
				of_node_put(led_node);
				return -EINVAL;
			}

			fctrl->flash_led[slot] = led_cdev;
			if (slot + 1 > fctrl->flash_num_sources)
				fctrl->flash_num_sources = slot + 1;
			soc_private->flash_max_current[slot] =
				fled->brightness.max / 1000;
			soc_private->flash_max_duration[slot] =
				fled->timeout.max / 1000;
		} else if (!strncmp(name, "torch", strlen("torch"))) {
			uint32_t torch_max_ua = 0;

			fctrl->torch_led[slot] = led_cdev;
			if (slot + 1 > fctrl->torch_num_sources)
				fctrl->torch_num_sources = slot + 1;
			of_property_read_u32(led_node, "led-max-microamp",
				&torch_max_ua);
			soc_private->torch_max_current[slot] =
				torch_max_ua / 1000;
		} else {
			CAM_ERR(CAM_FLASH, "unknown led name %s", name);
			of_node_put(led_node);
			return -EINVAL;
		}

		CAM_DBG(CAM_FLASH, "led %s flash max %d ma torch max %d ma",
			name, soc_private->flash_max_current[slot],
			soc_private->torch_max_current[slot]);
		of_node_put(led_node);
	}

	for (i = 0; i < CAM_FLASH_MAX_LED_TRIGGERS; i++) {
		if (fctrl->flash_led[i]) {
			mutex_lock(&fctrl->flash_led[i]->led_access);
			led_sysfs_disable(fctrl->flash_led[i]);
			mutex_unlock(&fctrl->flash_led[i]->led_access);
		}
		if (fctrl->torch_led[i]) {
			mutex_lock(&fctrl->torch_led[i]->led_access);
			led_sysfs_disable(fctrl->torch_led[i]);
			mutex_unlock(&fctrl->torch_led[i]->led_access);
		}
	}

	fctrl->led_class = true;

	return rc;
}

void cam_flash_led_class_put(struct cam_flash_ctrl *fctrl)
{
	int i;

	if (!fctrl->led_class)
		return;

	hrtimer_cancel(&fctrl->flash_timer);
	cam_flash_off(fctrl);

	for (i = 0; i < CAM_FLASH_MAX_LED_TRIGGERS; i++) {
		if (fctrl->flash_led[i]) {
			mutex_lock(&fctrl->flash_led[i]->led_access);
			led_sysfs_enable(fctrl->flash_led[i]);
			mutex_unlock(&fctrl->flash_led[i]->led_access);
		}
		if (fctrl->torch_led[i]) {
			mutex_lock(&fctrl->torch_led[i]->led_access);
			led_sysfs_enable(fctrl->torch_led[i]);
			mutex_unlock(&fctrl->torch_led[i]->led_access);
		}
	}
}

int cam_flash_get_dt_data(struct cam_flash_ctrl *fctrl,
	struct cam_hw_soc_info *soc_info)
{
	int32_t rc = 0;
	struct device_node *of_node = NULL;

	if (!fctrl) {
		CAM_ERR(CAM_FLASH, "NULL flash control structure");
		return -EINVAL;
	}

	soc_info->soc_private =
		kzalloc(sizeof(struct cam_flash_private_soc), GFP_KERNEL);
	if (!soc_info->soc_private) {
		rc = -ENOMEM;
		goto release_soc_res;
	}

	if (fctrl->of_node == NULL) {
		CAM_ERR(CAM_FLASH, "device node is NULL");
		rc = -EINVAL;
		goto free_soc_private;
	}

	of_node = fctrl->of_node;

	rc = cam_soc_util_get_dt_properties(soc_info);
	if (rc) {
		CAM_ERR(CAM_FLASH, "Get_dt_properties failed rc %d", rc);
		goto free_soc_private;
	}

#if __or(IS_ENABLED(CONFIG_LEDS_QPNP_FLASH_V2), \
			IS_ENABLED(CONFIG_LEDS_QTI_FLASH))
	rc = cam_get_source_node_info(of_node, fctrl, soc_info->soc_private);
	if (rc) {
		CAM_ERR(CAM_FLASH,
			"cam_flash_get_pmic_source_info failed rc %d", rc);
		goto free_soc_private;
	}
#endif
	rc = cam_flash_led_class_get(fctrl);
	if (rc) {
		CAM_ERR(CAM_FLASH, "cam_flash_led_class_get failed rc %d", rc);
		goto free_soc_private;
	}
	return rc;

free_soc_private:
	kfree(soc_info->soc_private);
	soc_info->soc_private = NULL;
release_soc_res:
	cam_soc_util_release_platform_resource(soc_info);
	return rc;
}
