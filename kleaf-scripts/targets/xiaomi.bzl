load("//build/kernel/kleaf:kernel.bzl", "kernel_abi")
load(":configs/canoe_consolidate.bzl", "canoe_consolidate_config")
load(":configs/canoe_perf.bzl", "canoe_perf_config")
load(":configs/xiaomi_common.bzl", "xiaomi_athens_config", "xiaomi_common_perf_config", "xiaomi_cs40l26_config", "xiaomi_songyuan_config", "xiaomi_nezha_config")
load(":kleaf-scripts/android_build.bzl", "define_typical_android_build")
load(":kleaf-scripts/image_opts.bzl", "boot_image_opts")
load(":target_variants.bzl", "xiaomi_targets")

_XIAOMI_TARGET_EXTRA_CONFIGS = {
    "athens": xiaomi_athens_config,
    "nezha": xiaomi_nezha_config,
    "popsicle": xiaomi_cs40l26_config,
    "pudding": {
        "CONFIG_CRYPTO_ZSTDP": "m",
        "CONFIG_ZSMALLOC_CHAIN_SIZE": "16",
    },
    "songyuan": xiaomi_songyuan_config,
}

def define_xiaomi_targets():
    consolidate_build_img_opts = boot_image_opts(
        earlycon_addr = "qcom_geni,0x00a9c000",
        kernel_vendor_cmdline_extras = [
            # do not sort
            "bootconfig",
            "console=ttyMSM0,115200n8",
            "qcom_geni_serial.con_enabled=1",
            "earlycon",
        ],
        board_kernel_cmdline_extras = [
            # do not sort
            "console=ttyMSM0,115200n8",
            "qcom_geni_serial.con_enabled=1",
            "earlycon",
            "ufshcd_core.uic_cmd_timeout=2000",
        ],
        board_bootconfig_extras = ["androidboot.serialconsole=1"],
    )

    perf_build_img_opts = boot_image_opts(
        earlycon_addr = "qcom_geni,0x00a9c000",
        kernel_vendor_cmdline_extras = [
            "bootconfig",
            "nosoftlockup console=ttynull qcom_geni_serial.con_enabled=0",
        ],
        board_kernel_cmdline_extras = [
            "nosoftlockup console=ttynull qcom_geni_serial.con_enabled=0",
        ],
        board_bootconfig_extras = ["androidboot.serialconsole=0"],
    )

    for target in xiaomi_targets:
        extra_config = _XIAOMI_TARGET_EXTRA_CONFIGS.get(target, {})
        perf_config = canoe_perf_config | xiaomi_common_perf_config | extra_config
        consolidate_config = perf_config | canoe_consolidate_config

        define_typical_android_build(
            name = target,
            module_lists_name = "canoe",
            consolidate_config = consolidate_config,
            perf_config = perf_config,
            consolidate_build_img_opts = consolidate_build_img_opts,
            perf_build_img_opts = perf_build_img_opts,
        )

        kernel_abi(
            name = "{}_perf_abi".format(target),
            kernel_build = "//common:kernel_aarch64",
            kernel_modules = [
                ":{}_perf_all_modules".format(target),
            ],
        )
