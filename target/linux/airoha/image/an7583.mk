define Build/an7583-preloader
  $(STAGING_DIR_HOST)/bin/fiptool create \
		--tb-fw $(STAGING_DIR_IMAGE)/an7583-bl2.bin \
		$(STAGING_DIR_IMAGE)/an7583_$1-bl2.fip
  cat $(STAGING_DIR_IMAGE)/an7583_$1-bl2.fip >> $@
endef

define Build/an7583-bl31-uboot
  $(STAGING_DIR_HOST)/bin/fiptool create \
		--soc-fw $(STAGING_DIR_IMAGE)/an7583-bl31.lzma \
		--nt-fw $(STAGING_DIR_IMAGE)/an7583_$1-u-boot.lzma \
		$(STAGING_DIR_IMAGE)/an7583_$1-bl31-u-boot.fip
  cat $(STAGING_DIR_IMAGE)/an7583_$1-bl31-u-boot.fip >> $@
endef

define Device/FitImageLzma
  KERNEL_SUFFIX := -uImage.itb
  KERNEL = kernel-bin | lzma | \
	fit lzma $$(KDIR)/image-$$(DEVICE_DTS).dtb
  KERNEL_NAME := Image
endef
define Device/vsol_an7583-common
  DEVICE_VENDOR := VSOL
  DEVICE_DTS_CONFIG := config@1
  DEVICE_PACKAGES := fitblk kmod-airoha-en7572 kmod-airoha-xpon \
	airoha-ponctl airoha-pond luci-app-pon
  KERNEL_SUFFIX := -kernel.bin
  KERNEL := kernel-bin | lzma
  KERNEL_NAME := Image
  KERNEL_INITRAMFS = kernel-bin | lzma | fit lzma $$(KDIR)/image-$$(DEVICE_DTS).dtb with-initrd
  KERNEL_INITRAMFS_SUFFIX := -uImage.itb
  BLOCKSIZE := 128k
  PAGESIZE := 2048
  IMAGE_SIZE := 32768k
  IMAGE/sysupgrade.bin = append-kernel | fit lzma $$(KDIR)/image-$$(DEVICE_DTS).dtb \
	external-static-with-rootfs | airoha-image-tclinux an7583 an7583_vsol | check-size | append-metadata
  ARTIFACT/tcboot.bin := airoha-image-tcboot an7583 an7583_vsol | check-size 512k
  ARTIFACT/tclinux.bin := append-image squashfs-sysupgrade.bin
  ARTIFACTS := tcboot.bin tclinux.bin
endef

define Device/vsol_v2902a-s
  $(call Device/vsol_an7583-common)
  DEVICE_MODEL := V2902A-S
  DEVICE_DTS := an7583-vsol-v2902a-s
  DEVICE_PACKAGES += kmod-sfp
endef
TARGET_DEVICES += vsol_v2902a-s
